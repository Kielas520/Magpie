# Copyright (c) 2023, NVIDIA CORPORATION.  All rights reserved.
#
# NVIDIA CORPORATION and its licensors retain all intellectual property
# and proprietary rights in and to this software, related documentation
# and any modifications thereto.  Any use, reproduction, disclosure or
# distribution of this software and related documentation without an express
# license agreement from NVIDIA CORPORATION is strictly prohibited.


from Utils import *
from datareader import *
import itertools
from learning.training.predict_score import *
from learning.training.predict_pose_refine import *
import yaml


class FoundationPose:
  def __init__(self, model_pts, model_normals, symmetry_tfs=None, mesh=None, scorer:ScorePredictor=None, refiner:PoseRefinePredictor=None, glctx=None, debug=0, debug_dir='./debug/novel_pose_debug/',
               # 6-DoF verification params
               detect_lost=True, lost_dist_factor=0.4,
               verify_render=True, verify_scale=0.25,
               verify_coverage_min=0.55, verify_resid_frac=0.25,
               verify_min_mask_px=800, reregister_every=0,
               # registration hypothesis params
               min_n_views=40, inplane_step=60):
    self.gt_pose = None
    self.ignore_normal_flip = True
    self.debug = debug
    self.debug_dir = debug_dir
    os.makedirs(debug_dir, exist_ok=True)

    self.reset_object(model_pts, model_normals, symmetry_tfs=symmetry_tfs, mesh=mesh)
    self.make_rotation_grid(min_n_views=min_n_views, inplane_step=inplane_step)

    self.glctx = glctx

    if scorer is not None:
      self.scorer = scorer
    else:
      self.scorer = ScorePredictor()

    if refiner is not None:
      self.refiner = refiner
    else:
      self.refiner = PoseRefinePredictor()

    self.pose_last = None   # Used for tracking; per the centered mesh

    # 6-DoF verification params
    self.detect_lost = detect_lost
    self.lost_dist_factor = lost_dist_factor
    self.verify_render = verify_render
    self.verify_scale = verify_scale
    self.verify_coverage_min = verify_coverage_min
    self.verify_resid_frac = verify_resid_frac
    self.verify_min_mask_px = verify_min_mask_px
    self.reregister_every = reregister_every

    # verification state (lazy init)
    self._vstate = None
    self.centroid_obj = None   # object-frame surface centroid (set after seed register)
    # obj_diag is set in reset_object() below


  def reset_object(self, model_pts, model_normals, symmetry_tfs=None, mesh=None):
    max_xyz = mesh.vertices.max(axis=0)
    min_xyz = mesh.vertices.min(axis=0)
    self.model_center = (min_xyz+max_xyz)/2
    if mesh is not None:
      self.mesh_ori = mesh.copy()
      # obj_diag: original mesh bbox diagonal (meters), for adaptive verification thresholds
      self.obj_diag = float(np.linalg.norm(max_xyz - min_xyz))
      mesh = mesh.copy()
      mesh.vertices = mesh.vertices - self.model_center.reshape(1,3)

    model_pts = mesh.vertices
    self.diameter = compute_mesh_diameter(model_pts=mesh.vertices, n_sample=10000)
    self.vox_size = max(self.diameter/20.0, 0.003)
    logging.info(f'self.diameter:{self.diameter}, vox_size:{self.vox_size}')
    self.dist_bin = self.vox_size/2
    self.angle_bin = 20  # Deg
    pcd = toOpen3dCloud(model_pts, normals=model_normals)
    pcd = pcd.voxel_down_sample(self.vox_size)
    self.max_xyz = np.asarray(pcd.points).max(axis=0)
    self.min_xyz = np.asarray(pcd.points).min(axis=0)
    self.pts = torch.tensor(np.asarray(pcd.points), dtype=torch.float32, device='cuda')
    self.normals = F.normalize(torch.tensor(np.asarray(pcd.normals), dtype=torch.float32, device='cuda'), dim=-1)
    logging.info(f'self.pts:{self.pts.shape}')
    self.mesh_path = None
    self.mesh = mesh
    if self.mesh is not None:
      self.mesh_path = f'/tmp/{uuid.uuid4()}.obj'
      self.mesh.export(self.mesh_path)
    self.mesh_tensors = make_mesh_tensors(self.mesh)

    if symmetry_tfs is None:
      self.symmetry_tfs = torch.eye(4).float().cuda()[None]
    else:
      self.symmetry_tfs = torch.as_tensor(symmetry_tfs, device='cuda', dtype=torch.float)

    logging.info("reset done")



  def get_tf_to_centered_mesh(self):
    tf_to_center = torch.eye(4, dtype=torch.float, device='cuda')
    tf_to_center[:3,3] = -torch.as_tensor(self.model_center, device='cuda', dtype=torch.float)
    return tf_to_center


  def to_device(self, s='cuda:0'):
    for k in self.__dict__:
      self.__dict__[k] = self.__dict__[k]
      if torch.is_tensor(self.__dict__[k]) or isinstance(self.__dict__[k], nn.Module):
        logging.info(f"Moving {k} to device {s}")
        self.__dict__[k] = self.__dict__[k].to(s)
    for k in self.mesh_tensors:
      logging.info(f"Moving {k} to device {s}")
      self.mesh_tensors[k] = self.mesh_tensors[k].to(s)
    if self.refiner is not None:
      self.refiner.model.to(s)
    if self.scorer is not None:
      self.scorer.model.to(s)
    if self.glctx is not None:
      self.glctx = dr.RasterizeCudaContext(s)



  def make_rotation_grid(self, min_n_views=40, inplane_step=60):
    cam_in_obs = sample_views_icosphere(n_views=min_n_views)
    logging.info(f'cam_in_obs:{cam_in_obs.shape}')
    rot_grid = []
    for i in range(len(cam_in_obs)):
      for inplane_rot in np.deg2rad(np.arange(0, 360, inplane_step)):
        cam_in_ob = cam_in_obs[i]
        R_inplane = euler_matrix(0,0,inplane_rot)
        cam_in_ob = cam_in_ob@R_inplane
        ob_in_cam = np.linalg.inv(cam_in_ob)
        rot_grid.append(ob_in_cam)

    rot_grid = np.asarray(rot_grid)
    logging.info(f"rot_grid:{rot_grid.shape}")
    rot_grid = mycpp.cluster_poses(30, 99999, rot_grid, self.symmetry_tfs.data.cpu().numpy())
    rot_grid = np.asarray(rot_grid)
    logging.info(f"after cluster, rot_grid:{rot_grid.shape}")
    self.rot_grid = torch.as_tensor(rot_grid, device='cuda', dtype=torch.float)
    logging.info(f"self.rot_grid: {self.rot_grid.shape}")


  def generate_random_pose_hypo(self, K, rgb, depth, mask, scene_pts=None):
    '''
    @scene_pts: torch tensor (N,3)
    '''
    ob_in_cams = self.rot_grid.clone()
    center = self.guess_translation(depth=depth, mask=mask, K=K)
    ob_in_cams[:,:3,3] = torch.tensor(center, device='cuda', dtype=torch.float).reshape(1,3)
    return ob_in_cams


  def guess_translation(self, depth, mask, K):
    vs,us = np.where(mask>0)
    if len(us)==0:
      logging.info(f'mask is all zero')
      return np.zeros((3))
    uc = (us.min()+us.max())/2.0
    vc = (vs.min()+vs.max())/2.0
    valid = mask.astype(bool) & (depth>=0.001)
    if not valid.any():
      logging.info(f"valid is empty")
      return np.zeros((3))

    zc = np.median(depth[valid])
    center = (np.linalg.inv(K)@np.asarray([uc,vc,1]).reshape(3,1))*zc

    if self.debug>=2:
      pcd = toOpen3dCloud(center.reshape(1,3))
      o3d.io.write_point_cloud(f'{self.debug_dir}/init_center.ply', pcd)

    return center.reshape(3)


  def register(self, K, rgb, depth, ob_mask, ob_id=None, glctx=None, iteration=5):
    '''Copmute pose from given pts to self.pcd
    @pts: (N,3) np array, downsampled scene points
    '''
    set_seed(0)
    logging.info('Welcome')

    if self.glctx is None:
      if glctx is None:
        self.glctx = dr.RasterizeCudaContext()
        # self.glctx = dr.RasterizeGLContext()
      else:
        self.glctx = glctx

    depth = erode_depth(depth, radius=2, device='cuda')
    depth = bilateral_filter_depth(depth, radius=2, device='cuda')

    if self.debug>=2:
      xyz_map = depth2xyzmap(depth, K)
      valid = xyz_map[...,2]>=0.001
      pcd = toOpen3dCloud(xyz_map[valid], rgb[valid])
      o3d.io.write_point_cloud(f'{self.debug_dir}/scene_raw.ply',pcd)
      cv2.imwrite(f'{self.debug_dir}/ob_mask.png', (ob_mask*255.0).clip(0,255))

    normal_map = None
    valid = (depth>=0.001) & (ob_mask>0)
    if valid.sum()<4:
      logging.info(f'valid too small, return')
      pose = np.eye(4)
      pose[:3,3] = self.guess_translation(depth=depth, mask=ob_mask, K=K)
      return pose

    if self.debug>=2:
      imageio.imwrite(f'{self.debug_dir}/color.png', rgb)
      cv2.imwrite(f'{self.debug_dir}/depth.png', (depth*1000).astype(np.uint16))
      valid = xyz_map[...,2]>=0.001
      pcd = toOpen3dCloud(xyz_map[valid], rgb[valid])
      o3d.io.write_point_cloud(f'{self.debug_dir}/scene_complete.ply',pcd)

    self.H, self.W = depth.shape[:2]
    self.K = K
    self.ob_id = ob_id
    self.ob_mask = ob_mask

    poses = self.generate_random_pose_hypo(K=K, rgb=rgb, depth=depth, mask=ob_mask, scene_pts=None)
    poses = poses.data.cpu().numpy()
    logging.info(f'poses:{poses.shape}')
    center = self.guess_translation(depth=depth, mask=ob_mask, K=K)

    poses = torch.as_tensor(poses, device='cuda', dtype=torch.float)
    poses[:,:3,3] = torch.as_tensor(center.reshape(1,3), device='cuda')

    add_errs = self.compute_add_err_to_gt_pose(poses)
    logging.info(f"after viewpoint, add_errs min:{add_errs.min()}")

    xyz_map = depth2xyzmap(depth, K)
    poses, vis = self.refiner.predict(mesh=self.mesh, mesh_tensors=self.mesh_tensors, rgb=rgb, depth=depth, K=K, ob_in_cams=poses.data.cpu().numpy(), normal_map=normal_map, xyz_map=xyz_map, glctx=self.glctx, mesh_diameter=self.diameter, iteration=iteration, get_vis=self.debug>=2)
    if vis is not None:
      imageio.imwrite(f'{self.debug_dir}/vis_refiner.png', vis)

    scores, vis = self.scorer.predict(mesh=self.mesh, rgb=rgb, depth=depth, K=K, ob_in_cams=poses.data.cpu().numpy(), normal_map=normal_map, mesh_tensors=self.mesh_tensors, glctx=self.glctx, mesh_diameter=self.diameter, get_vis=self.debug>=2)
    if vis is not None:
      imageio.imwrite(f'{self.debug_dir}/vis_score.png', vis)

    add_errs = self.compute_add_err_to_gt_pose(poses)
    logging.info(f"final, add_errs min:{add_errs.min()}")

    ids = torch.as_tensor(scores).argsort(descending=True)
    logging.info(f'sort ids:{ids}')
    scores = scores[ids]
    poses = poses[ids]

    logging.info(f'sorted scores:{scores}')

    best_pose = poses[0]@self.get_tf_to_centered_mesh()
    self.pose_last = poses[0]
    self.best_id = ids[0]

    if hasattr(self, 'mesh_ori') and self.mesh_ori is not None:
      self.centroid_obj = np.asarray(self.mesh_ori.vertices).mean(axis=0) - self.model_center

    self.poses = poses
    self.scores = scores

    return best_pose.data.cpu().numpy()


  def compute_add_err_to_gt_pose(self, poses):
    '''
    @poses: wrt. the centered mesh
    '''
    return -torch.ones(len(poses), device='cuda', dtype=torch.float)


  def track_one(self, rgb, depth, K, iteration, extra={}):
    if self.pose_last is None:
      logging.info("Please init pose by register first")
      raise RuntimeError
    logging.info("Welcome")

    depth = torch.as_tensor(depth, device='cuda', dtype=torch.float)
    depth = erode_depth(depth, radius=3, device='cuda')
    depth = bilateral_filter_depth(depth, radius=3, device='cuda')
    logging.info("depth processing done")

    xyz_map = depth2xyzmap_batch(depth[None], torch.as_tensor(K, dtype=torch.float, device='cuda')[None], zfar=np.inf)[0]

    pose, vis = self.refiner.predict(mesh=self.mesh, mesh_tensors=self.mesh_tensors, rgb=rgb, depth=depth, K=K, ob_in_cams=self.pose_last.reshape(1,4,4).data.cpu().numpy(), normal_map=None, xyz_map=xyz_map, mesh_diameter=self.diameter, glctx=self.glctx, iteration=iteration, get_vis=self.debug>=2)
    logging.info("pose done")
    if self.debug>=2:
      extra['vis'] = vis
    self.pose_last = pose
    return (pose@self.get_tf_to_centered_mesh()).data.cpu().numpy().reshape(4,4)
  
  def track_one_w_spec_last_pose(self, rgb, depth, K, iteration, spec_last_pose, extra={}):
    if self.pose_last is None:
      logging.info("Please init pose by register first")
      raise RuntimeError
    logging.info("Welcome")

    depth = torch.as_tensor(depth, device='cuda', dtype=torch.float)
    depth = erode_depth(depth, radius=3, device='cuda')
    depth = bilateral_filter_depth(depth, radius=3, device='cuda')
    logging.info("depth processing done")

    xyz_map = depth2xyzmap_batch(depth[None], torch.as_tensor(K, dtype=torch.float, device='cuda')[None], zfar=np.inf)[0]

    pose, vis = self.refiner.predict(mesh=self.mesh, mesh_tensors=self.mesh_tensors, rgb=rgb, depth=depth, K=K, ob_in_cams=spec_last_pose.reshape(1,4,4), normal_map=None, xyz_map=xyz_map, mesh_diameter=self.diameter, glctx=self.glctx, iteration=iteration, get_vis=self.debug>=2)
    logging.info("pose done")
    if self.debug>=2:
      extra['vis'] = vis
    self.pose_last = pose
    return (pose@self.get_tf_to_centered_mesh()).data.cpu().numpy().reshape(4,4)

  # ═══════════════════════════════════════════════════════════════
  # 6-DoF pose correctness detection (drift detection + recovery)
  # ═══════════════════════════════════════════════════════════════

  @staticmethod
  def _obs_centroid(depth, mask, K):
    """Back-project mask ∩ valid-depth pixels to 3D centroid (camera frame, meters).
    Returns None if fewer than 50 valid pixels."""
    m = mask.astype(bool) & (depth > 0.001)
    if int(m.sum()) < 50:
      return None
    vs, us = np.where(m)
    z = depth[vs, us]
    x = (us - K[0, 2]) / K[0, 0] * z
    y = (vs - K[1, 2]) / K[1, 1] * z
    return np.array([float(x.mean()), float(y.mean()), float(z.mean())])

  def _is_lost(self, pose, depth, mask, K):
    """Criterion A: translation / centroid check."""
    if pose[2, 3] <= 0.02:
      return True
    if self.obj_diag is None:
      return False
    c = self._obs_centroid(depth, mask, K)
    if c is None:
      return False
    return float(np.linalg.norm(pose[:3, 3] - c)) > self.lost_dist_factor * self.obj_diag

  def _render_check(self, pose, depth, mask, K):
    """Criterion B: render verification (coverage + depth residual)."""
    if self._vstate is None:
      s = self.verify_scale
      h, w = depth.shape[:2]
      Kv = K.copy().astype(np.float64); Kv[:2] *= s
      self._vstate = {'Kv': Kv, 'Hv': max(1, int(round(h * s))), 'Wv': max(1, int(round(w * s)))}
    Hv, Wv = self._vstate['Hv'], self._vstate['Wv']
    pt = torch.as_tensor(np.asarray(pose, dtype=np.float32).reshape(1, 4, 4), device='cuda')
    _, rdepth, _ = nvdiffrast_render(K=self._vstate['Kv'], H=Hv, W=Wv, ob_in_cams=pt,
                                     glctx=self.glctx, mesh_tensors=self.mesh_tensors)
    rdepth = rdepth[0].detach().cpu().numpy()
    sil = rdepth > 1e-4
    m = cv2.resize(mask.astype(np.uint8), (Wv, Hv), interpolation=cv2.INTER_NEAREST).astype(bool)
    d = cv2.resize(depth, (Wv, Hv), interpolation=cv2.INTER_NEAREST)
    inter = sil & m
    n_m, n_i = int(m.sum()), int(inter.sum())
    cov = n_i / n_m if n_m else np.nan
    overlap = inter & (d > 0.001)
    resid = (float(np.median(np.abs(rdepth[overlap] - d[overlap]))) if int(overlap.sum()) >= 20 else np.nan)
    iou_val = n_i / int((sil | m).sum()) if int((sil | m).sum()) else np.nan
    return {'coverage': cov, 'iou': iou_val, 'resid': resid, 'n_mask_px': n_m}

  def _verify_fail(self, q, mask):
    """Returns reason string if render check fails, else None."""
    if q is None or int(mask.sum()) < self.verify_min_mask_px:
      return None
    if np.isfinite(q['coverage']) and q['coverage'] < self.verify_coverage_min:
      return 'coverage'
    if self.obj_diag is not None and np.isfinite(q['resid']) and q['resid'] > self.verify_resid_frac * self.obj_diag:
      return 'resid'
    return None

  @staticmethod
  def _anchor(pose, c, centroid_obj):
    """Anchor candidate translation to observation centroid."""
    p = np.asarray(pose, dtype=np.float64).reshape(4, 4).copy()
    if c is not None and centroid_obj is not None:
      p[:3, 3] = c - p[:3, :3] @ centroid_obj
    return p

  def track_seq(self, rgb, depth, K, iteration, mask=None, extra={},
                rereg_iteration=None):
    """track_one with 6-DoF drift detection and re-register recovery."""
    if self.pose_last is None:
      logging.info("Please init pose by register first")
      raise RuntimeError

    pose = self.track_one(rgb=rgb, depth=depth, K=K, iteration=iteration, extra=extra)

    def _centered_pose_np():
      pl = self.pose_last
      if torch.is_tensor(pl): pl = pl.detach().cpu().numpy()
      return np.asarray(pl, dtype=np.float64).reshape(4, 4)

    q = None
    quality = {'coverage': np.nan, 'iou': np.nan, 'resid': np.nan, 'n_mask_px': 0, 'rereg': 0}
    mask_bool = mask.astype(bool) if mask is not None else None
    has_mask = mask_bool is not None and mask_bool.any()

    if self.verify_render and has_mask:
      try:
        q = self._render_check(_centered_pose_np(), depth, mask_bool, K)
        quality['coverage'] = q['coverage']; quality['iou'] = q['iou']
        quality['resid'] = q['resid']; quality['n_mask_px'] = q['n_mask_px']
      except Exception as e:
        logging.info(f"render check failed: {e}")

    reason = None
    if self.detect_lost and has_mask:
      if self._is_lost(_centered_pose_np(), depth, mask_bool, K):
        reason = 'centroid'
      elif self.verify_render:
        reason = self._verify_fail(q, mask_bool)

    if reason is not None:
      quality['rereg'] = 1
      logging.info(f"track_seq lost detected: {reason}, triggering re-register")
      reg_mask_uint8 = (mask_bool.astype(np.uint8)) * 255
      _rereg_iter = rereg_iteration if rereg_iteration is not None else iteration
      pose_reg = self.register(K=K, rgb=rgb, depth=depth, ob_mask=reg_mask_uint8, iteration=_rereg_iter)
      c = self._obs_centroid(depth, mask_bool, K)

      if self.verify_render and c is not None and self.centroid_obj is not None:
        pa = self._anchor(_centered_pose_np(), c, self.centroid_obj)
        pb = self._anchor(pose_reg, c, self.centroid_obj)
        try:
          qa = self._render_check(pa, depth, mask_bool, K)
          qb = self._render_check(pb, depth, mask_bool, K)
          sa = qa['coverage'] if np.isfinite(qa['coverage']) else -1.0
          sb = qb['coverage'] if np.isfinite(qb['coverage']) else -1.0
          if abs(sa - sb) <= 0.02:
            ra = qa['resid'] if np.isfinite(qa['resid']) else np.inf
            rb = qb['resid'] if np.isfinite(qb['resid']) else np.inf
            take_reg = rb <= ra
          else:
            take_reg = sb > sa
        except Exception:
          take_reg = False
      elif c is not None:
        pl_np = _centered_pose_np()
        d_tr = float(np.linalg.norm(pl_np[:3, 3] - c))
        d_rg = float(np.linalg.norm(pose_reg[:3, 3] - c))
        take_reg = d_rg <= d_tr
      else:
        take_reg = True

      if take_reg:
        pose = pose_reg
        tf_to_center = self.get_tf_to_centered_mesh()
        pose_reg_centered = np.linalg.inv(tf_to_center.data.cpu().numpy()) @ pose_reg
        self.pose_last = torch.as_tensor(pose_reg_centered, device='cuda', dtype=torch.float)
        logging.info(f"track_seq: took register candidate (reason={reason})")

      if self.verify_render and has_mask:
        try:
          q = self._render_check(_centered_pose_np(), depth, mask_bool, K)
          quality['coverage'] = q['coverage']; quality['iou'] = q['iou']
          quality['resid'] = q['resid']
        except Exception:
          pass

    return pose, quality, reason

