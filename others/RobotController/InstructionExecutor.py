# Step_upper_schedule/SoundPlanner/InstructionExecutor.py

# 标准库
import io
import time
import math

# 第三方库
import cv2
import requests
import numpy as np
from PIL import Image
from loguru import logger
from scipy.spatial.transform import Rotation as R

# 自定义库
from manual_claw_control import ClawController

from Step_middle_manipulation_pose.GraspnetClient.upload_and_get_result import (
    compute_object_pose_in_base,
    upload_images_by_rule,
)

from Step_upper_schedule.SoundPlanner.config import (
    CURRENT_DIR,
    RESTRICTION_POINTS,
    RECOGNITION_ORIENTATION,
    MAIN_CAMERA,
    RESTRICTION_Z,
    Z_LENGTH,
    SOUND_CONTROL_INIT_POSE,
    SMALL_OBJ_BIAS,
    BIG_OBJ_BIAS,
    SMALL_OBJ_PX,
    HO_PERSON_FOLLOW_MM,
    HO_WAIT_TIME,
    MVT_OBJ_FOLLOW_MM,
    MVT_WAIT_TIME,
    MVO_OBJ_FOLLOW_MM,
    MVO_WAIT_TIME,
)


class InstructionExecutor(object):
    """
    指令执行器
    """

    def __init__(self, positionQueue, cameras):
        self.cameras = cameras
        self.positionQueue = positionQueue
        # 加载预训练的Sentence-BERT模型
        # self.model = SentenceTransformer('./sentence-transformers/paraphrase-multilingual-mpnet-base-v2')

        # 用于标志机械臂是否处于抓紧的状态
        self.grip_flag = False
        # 用于记录最后一次抓取的位置
        self.last_grip_pose = None
        # 用于估计物体的高度
        # self.pcl_processor = PointCloudPlace(camera)
        # 最后一次抓取的高度
        self.last_grip_height = 0

        self.claw = ClawController()

    # 插值算法，得到两点之间，固定插值距离的下一个点，当两点距离过近的时候，固定插值距离会自动衰减
    def interpolate_with_fixed_distance(self, p1, p2, d):
        """六维空间中线性插值函数，返回给定固定距离的插值点"""
        # 确保输入是numpy数组以便进行向量运算
        p1 = np.array(p1)
        p2 = np.array(p2)

        # 计算总距离
        total_distance = np.linalg.norm(p2 - p1)

        if total_distance == 0:
            return p1.tolist()  # 如果两点重合，直接返回一个点

        # 计算方向向量并归一化
        direction_vector = p2 - p1
        unit_direction_vector = direction_vector / total_distance

        points = []
        current_point = p1.copy()
        steps = int(np.ceil(total_distance / d))  # 向上取整以确保覆盖整个路径

        for _ in range(steps):
            points.append(current_point.tolist())
            current_point += unit_direction_vector * d

            # 检查是否接近终点，避免浮点数误差导致越过终点
            if np.linalg.norm(current_point - p2) <= d:
                # 获取每个数组中元素的符号
                sign_array1 = np.sign(p2 - current_point)
                sign_array2 = np.sign(p2 - p1)

                # 比较两个符号数组，并检查所有位置的符号是否相同
                same_sign = np.all(sign_array1 == sign_array2)
                if same_sign:
                    continue
                else:
                    break

        # 添加最后一个点，确保达到终点
        points.append(p2.tolist())

        return points

    # 计算两个坐标的距离
    def location_distance(self, p1, p2):
        x1, y1, z1 = p1
        x2, y2, z2 = p2
        return math.sqrt((x2 - x1) ** 2 + (y2 - y1) ** 2 + (z2 - z1) ** 2)

    def is_point_in_triangle(self, pt, v1, v2, v3):
        def sign(p1, p2, p3):
            return (p1[0] - p3[0]) * (p2[1] - p3[1]) - (p2[0] - p3[0]) * (p1[1] - p3[1])

        b1 = sign(pt, v1, v2) < 0.0
        b2 = sign(pt, v2, v3) < 0.0
        b3 = sign(pt, v3, v1) < 0.0

        return (b1 == b2) and (b2 == b3)

    # 判断目标点是否在四个点的范围内，只适用于凸四边形
    def is_point_in_convex_quad(self, pt, q1, q2, q3, q4):
        if self.is_point_in_triangle(pt, q1, q2, q3) or self.is_point_in_triangle(
            pt, q3, q4, q1
        ):
            return True
        else:
            logger.warning("目标超出 x,y 范围限制, 请将物体移到限制范围内")
            return False

    # # 把目标物体映射成物体列表里面的最相似的物体
    # def get_similar_object(self, targetObject, objects):
    #     # 将目标词语和物体数组中的所有词语编码为向量
    #     embeddings_target = self.model.encode(targetObject, convert_to_tensor=True)
    #     embeddings_objects = self.model.encode(objects, convert_to_tensor=True)

    #     # 计算目标词语与物体数组中每个物体之间的余弦相似度
    #     cosine_scores = util.pytorch_cos_sim(embeddings_target, embeddings_objects)

    #     # 找到最相似的物体及其相似度得分
    #     max_similarity_index = cosine_scores.argmax().item()
    #     most_similar_object = objects[max_similarity_index]
    #     similarity_score = cosine_scores[0][max_similarity_index].item()

    #     # 输出结果
    #     print(f"与 '{targetObject}' 最相似的物体是: '{most_similar_object}'，相似度为: {similarity_score:.4f}")
    #     return most_similar_object

    # 执行指令
    # def instruction_execute(self, actions, objects, object_xyz_queue, init_object_bbox_queue, realtime_object_bbox_queue, robot, object_bbox_dict, init_pose):
    def instruction_execute(
        self,
        actions,
        objects,
        object_xyz_queue,
        user_xyz_queue,
        realtime_object_bbox_queue,
        robot,
        init_pose,
    ):
        """
        执行指令
        """
        print("开始执行指令！")

        self.claw.release()

        print("任务开始前松开夹爪")

        # 记录移开的位置
        if "moveOut" in actions:
            moveOut_index = actions.index("moveOut")
            moveOut_location = object_xyz_queue.get()[objects[moveOut_index]]
            if moveOut_location[0] < 400:
                moveOut_location[0] += 150
            else:
                moveOut_location[0] -= 150
            print("moveOut位置为：", moveOut_location)

        # 记录需要清洁的位置
        if "clean" in actions:
            clean_index = actions.index("clean")
            clean_location = object_xyz_queue.get()[objects[clean_index]]
            print("clean位置为：", clean_location)

        # 记录所有物体的初始位置，在moveTo之前，若发现物体与初始位置差别很大，就挪开机械臂
        ori_object_position_dict = {}
        # count = 0
        # while len(ori_object_position_dict) == 0:
        s = "".join(objects)
        if len(s) != 0:
            ori_object_position_dict = object_xyz_queue.get()

        print("物体初始位置为：", ori_object_position_dict)

        for i in range(len(objects)):
            # # 若找不到物体，则映射到最相似的物体
            # if actions[i] != 'release' and objects[i] not in object_position_dict.keys():
            #    objects[i] = self.get_similar_object(objects[i],list(object_position_dict.keys()))

            # 若发现机械臂挡住了下一个物体的识别，则把机械臂挪开
            # if i != 0 and last

            # 放入当前要追踪的物体的bbox
            # if objects[i] != "":
            #     init_object_bbox_queue.put({objects[i]: object_bbox_dict[objects[i]]})
            result = -1

            if actions[i] == "grip":
                # 取出目标物体的实时边界框
                realTimeBbox = realtime_object_bbox_queue.get()[objects[i]]

                # 如果物体比较小或者比较矮，直接直上直下， 单位是像素
                object_width = realTimeBbox[2] - realTimeBbox[0]
                object_height = realTimeBbox[3] - realTimeBbox[1]

                is_small_object = (
                    object_width < SMALL_OBJ_PX and object_height < SMALL_OBJ_PX
                )

                logger.info(
                    f"物体大小判断结果: {is_small_object}，宽度: {object_width}px, 高度: {object_height}px"
                )

                if is_small_object:
                    # or object_position_dict[objects[i]][2] < 10 + Z_LENGTH:

                    logger.info("物体比较小或者比较矮，直接抓取")

                    result = self.vertical_grip(
                        objects[i], object_xyz_queue, robot, init_pose
                    )

                else:
                    logger.info("物体较大，计算抓取位姿中。。。")

                    # 获取抓取位姿
                    pose = self.get_grip_coord(
                        robot, objects[i], realtime_object_bbox_queue
                    )

                    if pose is None:
                        logger.warning("抓取位姿计算失败，垂直抓取中。。。")
                        result = self.vertical_grip(
                            objects[i], object_xyz_queue, robot, init_pose
                        )
                    else:
                        logger.success("抓取位姿计算成功，抓取中。。。")
                        pose_flipped = self.rotate_around_end_effector_z_new(pose)

                        # 计算两个轴角对应的旋转矩阵，然后求相对旋转角度
                        pose_difference = self.axis_angle_difference(
                            robot.get_ee_pose()[1], pose
                        )
                        pose_flipped_difference = self.axis_angle_difference(
                            robot.get_ee_pose()[1], pose_flipped
                        )
                        # 使用轴角的差来度量位置的差距
                        # pose_difference = np.sum(np.abs(robot.get_ee_pose()[1][3:] - pose[3:]))
                        # pose_flipped_difference = np.sum(np.abs(robot.get_ee_pose()[1][3:] - pose_flipped[3:]))

                        if abs(pose_difference) > abs(pose_flipped_difference):
                            print("pose的z轴方向被旋转180度了")
                            print("原始pose：", pose)
                            print("翻转pose：", pose_flipped)
                            print("pose_difference：", pose_difference)
                            print("pose_flipped_difference：", pose_flipped_difference)
                            pose = pose_flipped

                        pose = pose.tolist()

                        # # 取出目标物体的位置
                        # object_position_dict = object_xyz_queue.get()
                        # print("目标物体位置为: ",object_position_dict)
                        # if objects[i] not in object_position_dict.keys():
                        #     return -1
                        #
                        # # z轴限制,防止碰撞
                        # if object_position_dict[objects[i]][2] < 100:
                        #     object_position_dict[objects[i]][2] = 100

                        # 松开抓手，并移动到预备抓取位置
                        # self.claw_agent.release(speed_percent=80, force_percent=50)
                        self.claw.release()
                        # target_position_millimeter = robot.move_in_axis(object_position_dict[object][:3] + pose[3:], 400 + Z_LENGTH, axis = "-z")

                        # 计算机械臂末端的顶部的位置
                        head_position = robot.move_in_axis(
                            pose, 400 + Z_LENGTH, axis="-z"
                        )
                        print("head_posision:", head_position)
                        # xy范围限制，如果在限制范围内，才用多角度抓取，否则垂直抓
                        quad_points = RESTRICTION_POINTS
                        if self.is_point_in_convex_quad(
                            head_position[:2], *quad_points
                        ):
                            target_position_millimeter = robot.move_in_axis(
                                pose, 300 + Z_LENGTH, axis="-z"
                            )
                            target_position_meter = list(target_position_millimeter)
                            target_position_meter[0] = (
                                target_position_millimeter[0] / 1000
                            )
                            target_position_meter[1] = (
                                target_position_millimeter[1] / 1000
                            )
                            target_position_meter[2] = (
                                target_position_millimeter[2] / 1000
                            )
                            self.positionQueue.put(
                                target_position_meter[:2]
                                + [robot.get_ee_pose()[1][2]]
                                + target_position_meter[3:]
                            )
                            wait_time = 5
                            # 等待机械臂移动到预备抓取位置,最多等5s
                            start_time = time.time()
                            last_orientation = robot.get_ee_pose()[1][3:]
                            while True:
                                position_distance = self.location_distance(
                                    robot.get_ee_pose()[1][:3],
                                    target_position_meter[:2]
                                    + [robot.get_ee_pose()[1][2]],
                                )
                                orientation_distance = self.location_distance(
                                    robot.get_ee_pose()[1][3:], last_orientation
                                )
                                if (
                                    position_distance < 0.020
                                    and orientation_distance < 0.020
                                ) or (time.time() - start_time) > wait_time:
                                    break

                            result = self.grip(
                                objects[i], object_xyz_queue, robot, pose
                            )
                        else:
                            result = self.vertical_grip(
                                objects[i], object_xyz_queue, robot, init_pose
                            )

                # 如果下一步需要放置，那么需要先移动到放置点
                if (
                    (i != len(objects) - 1)
                    and actions[i + 1] == "release"
                    and result == 0
                ):
                    # 移动至物体处
                    self.positionQueue.put(self.last_grip_pose)
                    time.sleep(2)

                # self.last_grip_height = robot.get_ee_pose()[1][2]
                print("grip done")

            if actions[i] == "moveTo":
                # 取出目标物体的位置
                object_position_dict = object_xyz_queue.get()
                if objects[i] not in object_position_dict.keys():
                    return -1
                # 计算与初始位置的距离
                distance = self.location_distance(
                    object_position_dict[objects[i]],
                    ori_object_position_dict[objects[i]],
                )

                if distance > 50:
                    # 挪开机械臂
                    if robot.get_ee_pose()[1][0] - 0.100 > 0.135:
                        new_x = robot.get_ee_pose()[1][0] - 0.100
                    else:
                        new_x = 0.135
                    new_y = robot.get_ee_pose()[1][1]
                    new_z = robot.get_ee_pose()[1][2] + 0.100
                    self.positionQueue.put([new_x, new_y, new_z] + init_pose[3:])

                result = self.vertical_moveTo(
                    objects[i], object_xyz_queue, robot, init_pose
                )

                # 更新初始位置
                # 取出目标物体的位置
                object_position_dict = object_xyz_queue.get()
                if objects[i] not in object_position_dict.keys():
                    return -1
                ori_object_position_dict[objects[i]] = object_position_dict[objects[i]]

                time.sleep(2)
                print("moveTo done")

            if actions[i] == "moveOut":
                result = self.vertical_moveOut(moveOut_location, robot, init_pose)  # type: ignore
                print("moveOut done")

            if actions[i] == "clean":
                result = self.clean(clean_location, robot, init_pose)  # type: ignore
                print("clean done")

            if actions[i] == "release":
                result = self.release(init_pose, robot)
                print("release done")

            if actions[i] == "handOver":
                result = self.handOver(user_xyz_queue, robot, init_pose)
                print("handOver done")

            logger.info(f"{actions[i]} 运行结果: {result}")

            # 若执行失败，则停止执行并报错
            if result != 0:
                logger.error(actions[i], "，执行失败")
                logger.error("无法移动到目的地")
                return False
            else:
                if actions[i] == "grip":
                    self.grip_flag = True
                if actions[i] == "moveTo":
                    self.grip_flag = False

                    # # 获取
                    # object_position_dict = object_xyz_queue.get()
                    # if object not in object_position_dict.keys():
                    #     return -1
                    # location = object_position_dict[object]
        return True

    def vertical_moveOut(self, location, robot, init_pose):
        # 机械臂移动到目标位置之后，最大的等待时间
        wait_time = MVO_WAIT_TIME
        # # 松开抓手
        # #self.claw_agent.release(speed_percent=80, force_percent=50)
        self.claw.release()
        # # 必须等抓手完全松开才能移动，否则会有意外发生，如何能使得抓手与机械臂串行化呢？
        # time.sleep(3)
        # 记录上一次到达的位置
        lastLocation = None
        distance = None
        start_time = time.time()
        # start_time = None
        # count = 0
        # 移动至物体上方
        while True:
            # xy范围限制
            quad_points = RESTRICTION_POINTS
            if not self.is_point_in_convex_quad(location[:2], *quad_points):
                continue
            # z范围限制
            if location[2] > 360 + Z_LENGTH:
                continue
            if location[2] < 0 + Z_LENGTH:
                location[2] = 0 + Z_LENGTH

            if lastLocation is not None:
                distance = self.location_distance(lastLocation[:3], location[:3])
                # if distance >10:
                #     start_time = time.time()

            if time.time() - start_time > 10:
                # 将时间戳转换为本地时间的结构化时间
                local_time = time.localtime(start_time)
                hour = local_time.tm_hour
                minute = local_time.tm_min
                second = local_time.tm_sec
                time_str = f"{hour:02d}:{minute:02d}:{second:02d}"
                print("start_time:", time_str)

                # 将时间戳转换为本地时间的结构化时间
                local_time = time.localtime(time.time())
                hour = local_time.tm_hour
                minute = local_time.tm_min
                second = local_time.tm_sec
                time_str = f"{hour:02d}:{minute:02d}:{second:02d}"
                print("time.time():", time_str)

                print("总时间超时结束")
                break

            # print("location", [location[0] / 1000, location[1] / 1000, (location[2] + 300) / 1000] + init_pose[3:])
            # # 如果还没到目标点，那就移动过去
            # self.positionQueue.put([location[0] / 1000, location[1] / 1000, (location[2] + 300) / 1000] + init_pose[3:])

            if distance is None or distance > MVO_OBJ_FOLLOW_MM:
                logger.info(f"vertical_moveOut 没到目标点, 距离: {distance}")
                # 如果还没到目标点，那就移动过去
                self.positionQueue.put(
                    [location[0] / 1000, location[1] / 1000, (location[2] + 300) / 1000]
                    + init_pose[3:]
                )
                # self.positionQueue.put(target_position + target_rad)

                # 开始计时，当机械臂到达目标点后，在固定时间内物体不动，那么就结束移动
                start_time = time.time()

                # 将时间戳转换为本地时间的结构化时间
                local_time = time.localtime(start_time)
                hour = local_time.tm_hour
                minute = local_time.tm_min
                second = local_time.tm_sec
                time_str = f"{hour:02d}:{minute:02d}:{second:02d}"
                # print("更新start_time:", time_str)
                # print("distance:",distance)
                # print("更新位置:", [location[0] / 1000, location[1] / 1000, (location[2] + 300) / 1000])

            if start_time is not None and time.time() - start_time > wait_time:
                # 将时间戳转换为本地时间的结构化时间
                local_time = time.localtime(start_time)
                hour = local_time.tm_hour
                minute = local_time.tm_min
                second = local_time.tm_sec
                time_str = f"{hour:02d}:{minute:02d}:{second:02d}"
                print("start_time:", time_str)

                # 将时间戳转换为本地时间的结构化时间
                local_time = time.localtime(time.time())
                hour = local_time.tm_hour
                minute = local_time.tm_min
                second = local_time.tm_sec
                time_str = f"{hour:02d}:{minute:02d}:{second:02d}"
                print("time.time():", time_str)
                print("到达后超时结束")
                break

            lastLocation = location  # 记录上一次到达的位置

        distance = self.location_distance(
            robot.get_ee_pose()[0][:3], [location[0], location[1], (location[2] + 300)]
        )

        # # print("distance:", distance)
        return 0

    def clean(self, location, robot, init_pose):
        # xy范围限制
        quad_points = RESTRICTION_POINTS
        if not self.is_point_in_convex_quad(location[:2], *quad_points):
            return -1
        # z范围限制
        if location[2] > 560 + Z_LENGTH:
            return -1
        if location[2] < 228 + Z_LENGTH + 10:
            location[2] = 228 + Z_LENGTH + 10

        # 移动到目标物体处
        self.positionQueue.put(
            [location[0] / 1000, location[1] / 1000, (location[2] + 30) / 1000]
            + init_pose[3:]
        )
        time.sleep(2)
        for i in range(3):
            # 擦左边
            self.positionQueue.put(
                [
                    (location[0] + 100) / 1000,
                    location[1] / 1000,
                    (location[2] + 10) / 1000,
                ]
                + init_pose[3:]
            )
            time.sleep(1)
            # 擦右边
            self.positionQueue.put(
                [
                    (location[0] - 100) / 1000,
                    location[1] / 1000,
                    (location[2] + 10) / 1000,
                ]
                + init_pose[3:]
            )
            time.sleep(1)
            # 擦前边
            self.positionQueue.put(
                [
                    location[0] / 1000,
                    (location[1] + 100) / 1000,
                    (location[2] + 10) / 1000,
                ]
                + init_pose[3:]
            )
            time.sleep(1)
            # 擦后边
            self.positionQueue.put(
                [
                    location[0] / 1000,
                    (location[1] - 100) / 1000,
                    (location[2] + 10) / 1000,
                ]
                + init_pose[3:]
            )
            time.sleep(1)

        return 0

    def handOver(self, user_xyz_queue, robot, init_pose):
        
        ## 运动到中间点位， 避免递给人运动到奇异点
        logger.info("递给用户开始")
        pose = robot.get_ee_pose()
        logger.debug(f"当前末端位置: {pose}")

        origin_UR_pose = pose[1]

        middle_pose = [0.492, -0.236, origin_UR_pose[2]+0.1] + origin_UR_pose[3:]

        self.positionQueue.put(middle_pose)

        logger.success(f'等待1秒运动到 middle_pose: {middle_pose}')
        time.sleep(1)  

        ## 开始递给人

        # 机械臂移动到目标位置之后，最大的等待时间
        wait_time = HO_WAIT_TIME  # 演示用3秒
        # wait_time = 10  # 调试用10秒
        # # 松开抓手
        # #self.claw_agent.release(speed_percent=80, force_percent=50)
        # self.claw.release()
        # # 必须等抓手完全松开才能移动，否则会有意外发生，如何能使得抓手与机械臂串行化呢？
        # time.sleep(3)
        # 记录上一次到达的位置
        lastLocation = None
        distance = None
        start_time = time.time()
        # start_time = None
        # count = 0

        while True:
            # 取出目标人物的位置
            user_position_dict = user_xyz_queue.get()

            location = list(user_position_dict.values())[0]
            location[1] = -308 + Z_LENGTH
            # location[2] = 353
            location[2] = 453
            location[3:] = RECOGNITION_ORIENTATION
            location[0] -= 100
            # x范围限制
            if location[0] > 700:
                location[0] = 700
            if location[0] < -289:
                location[0] = -289

            if lastLocation is not None:
                distance = self.location_distance(lastLocation[:3], location[:3])
                # if distance >10:
                #     start_time = time.time()

            if time.time() - start_time > 7:
                # 将时间戳转换为本地时间的结构化时间
                local_time = time.localtime(start_time)
                hour = local_time.tm_hour
                minute = local_time.tm_min
                second = local_time.tm_sec
                time_str = f"{hour:02d}:{minute:02d}:{second:02d}"
                print("start_time:", time_str)

                # 将时间戳转换为本地时间的结构化时间
                local_time = time.localtime(time.time())
                hour = local_time.tm_hour
                minute = local_time.tm_min
                second = local_time.tm_sec
                time_str = f"{hour:02d}:{minute:02d}:{second:02d}"
                print("time.time():", time_str)

                print("总时间超时结束")
                break

            print("location", location)
            print("distance: ", distance)

            if (
                distance is None or distance > HO_PERSON_FOLLOW_MM
            ):  # 追人阈值，人移动大于这个距离之后就会让机械臂移动
                logger.info(f"handOver 没到目标点, 距离: {distance}")
                # 如果还没到目标点，那就移动过去
                self.positionQueue.put(
                    [location[0] / 1000, location[1] / 1000, location[2] / 1000]
                    + location[3:]
                )
                # self.positionQueue.put(target_position + target_rad)

                # 开始计时，当机械臂到达目标点后，在固定时间内物体不动，那么就结束移动
                start_time = time.time()

                # 将时间戳转换为本地时间的结构化时间
                local_time = time.localtime(start_time)
                hour = local_time.tm_hour
                minute = local_time.tm_min
                second = local_time.tm_sec
                time_str = f"{hour:02d}:{minute:02d}:{second:02d}"
                # print("更新start_time:", time_str)
                # print("distance:",distance)
                # print("更新位置:", location)

            if start_time is not None and time.time() - start_time > wait_time:
                # 将时间戳转换为本地时间的结构化时间
                local_time = time.localtime(start_time)
                hour = local_time.tm_hour
                minute = local_time.tm_min
                second = local_time.tm_sec
                time_str = f"{hour:02d}:{minute:02d}:{second:02d}"
                print("start_time:", time_str)

                # 将时间戳转换为本地时间的结构化时间
                local_time = time.localtime(time.time())
                hour = local_time.tm_hour
                minute = local_time.tm_min
                second = local_time.tm_sec
                time_str = f"{hour:02d}:{minute:02d}:{second:02d}"
                print("time.time():", time_str)

                print("到达后超时结束")
                break

            lastLocation = location
            # time.sleep(3)
            # break

        distance = self.location_distance(robot.get_ee_pose()[0][:3], location[:3])
        # print("distance:", distance)
        # if distance > 20:
        #     return -1

        print("放下物体，交给用户")
        time.sleep(1)
        # 放下物体
        # self.claw_agent.release(speed_percent=80, force_percent=50)
        self.claw.release()
        time.sleep(2)
        # go back       

        ## 再次移动到中间位置， 防止回初始位置时遇到奇异点
        self.positionQueue.put(middle_pose)
        logger.success(f'等待1秒运动到 middle_pose: {middle_pose}')
        time.sleep(1.5)

        self.positionQueue.put(init_pose)

        return 0

    def grip(self, object, object_xyz_queue, robot, pose):
        # 等待机械臂移动的最大时间
        wait_time = 15

        # 移动到物体处
        # target_position_millimeter = robot.move_in_axis(object_position_dict[object][:3] + pose[3:], 200 + Z_LENGTH, axis = "-z")
        # target_position_millimeter = robot.move_in_axis(pose, 160 + Z_LENGTH, axis = "-z")
        # target_position_millimeter = robot.move_in_axis(pose, 228 + Z_LENGTH, axis = "-z")
        # target_position_millimeter = robot.move_in_axis(pose, 228 - 10 + Z_LENGTH, axis = "-z")
        target_position_millimeter = robot.move_in_axis(
            pose, 228 - 20 + Z_LENGTH, axis="-z"
        )
        # 计算末端位置
        tail_position_millimeter = robot.move_in_axis(pose, 160, axis="-z")

        target_position_millimeter[2] += BIG_OBJ_BIAS[2]

        # z轴限制,防止碰撞
        if target_position_millimeter[2] < RESTRICTION_Z:
            target_position_millimeter[2] = RESTRICTION_Z

        target_position_meter = list(target_position_millimeter)
        target_position_meter[0] = target_position_millimeter[0] / 1000
        target_position_meter[1] = target_position_millimeter[1] / 1000
        target_position_meter[2] = target_position_millimeter[2] / 1000 
        print("单独 grip() 抓取位置：", target_position_millimeter)
        self.positionQueue.put(target_position_meter)

        print("物体被抓取时所处的位置：", target_position_meter)
        # time.sleep(3)
        self.last_grip_pose = target_position_meter

        # 等待机械臂移动到物体处,最多等5s
        start_time = time.time()
        while True:
            distance = self.location_distance(
                robot.get_ee_pose()[1][:3], target_position_meter[:3]
            )
            if distance < 0.020 or (time.time() - start_time) > wait_time:
                break
        # if distance >20:
        #     return  -1

        # 抓取物体
        # self.claw_agent.grip(speed_percent=80, force_percent=50)
        self.claw.grip()
        time.sleep(2)

        # 抓取后移动至物体上方
        # result = robot.moveL([location[0] / 1000, location[1] / 1000, (location[2] + 300) / 1000, 2.883, -1.254, -0.005], acc=0.2, vel=0.1)
        target_position_meter[2] = target_position_meter[2] + 0.2

        self.positionQueue.put(target_position_meter)
        time.sleep(1)
        target_position_meter[3:] = SOUND_CONTROL_INIT_POSE[3:]
        self.positionQueue.put(target_position_meter)
        time.sleep(2)
        return 0

    # 垂直抓取
    def vertical_grip(self, object, object_xyz_queue, robot, init_pose):
        # 等待机械臂移动的最大时间
        wait_time = 3

        if self.grip_flag:
            # 松开抓手
            # self.claw_agent.release(speed_percent=80, force_percent=50)
            self.claw.release()
            # 必须等抓手完全松开才能移动，否则会有意外发生，如何能使得抓手与机械臂串行化呢？
            time.sleep(3)

        # 取出目标物体的位置
        object_position_dict = object_xyz_queue.get()
        if object not in object_position_dict.keys():
            return -1
        location = object_position_dict[object]

        # xy范围限制
        quad_points = RESTRICTION_POINTS
        if not self.is_point_in_convex_quad(location[:2], *quad_points):
            return -1
        
        # z范围限制
        if location[2] > 360 + Z_LENGTH:
            return -1

        logger.warning(f"location[2]: {location[2]}")

        # 防止碰撞
        if location[2] < RESTRICTION_Z:
            location[2] = RESTRICTION_Z

        logger.warning(f"location[2]: {location[2]}")

        # 移动至物体处
        self.positionQueue.put(
            [location[0] / 1000, location[1] / 1000, location[2] / 1000]
            + init_pose[3:]
        )

        logger.success(f"物体被抓取时所处的位置：{location}")

        # time.sleep(3)
        self.last_grip_pose = [
            location[0] / 1000,
            location[1] / 1000,
            location[2] / 1000,
        ] + init_pose[3:]
        start_time = time.time()
        # 等待机械臂移动到物体处
        while True:
            distance = self.location_distance(
                robot.get_ee_pose()[0][:3],
                [location[0], location[1], location[2]],
            )
            if distance < 30 or time.time() - start_time > wait_time:
                break
        # if distance >20:
        #     return  -1

        # 抓取物体
        # self.claw_agent.grip(speed_percent=80, force_percent=50)
        self.claw.grip()
        time.sleep(2)

        # 抓取后移动至物体上方
        # result = robot.moveL([location[0] / 1000, location[1] / 1000, (location[2] + 300) / 1000, 2.883, -1.254, -0.005], acc=0.2, vel=0.1)
        self.positionQueue.put(
            [location[0] / 1000, location[1] / 1000, (location[2] + 300) / 1000]
            + init_pose[3:]
        )
        time.sleep(1)
        return 0

    def moveTo(self, object, object_xyz_queue, robot):
        # # 松开抓手
        # #self.claw_agent.release(speed_percent=80, force_percent=50)
        # self.claw.release()
        # # 必须等抓手完全松开才能移动，否则会有意外发生，如何能使得抓手与机械臂串行化呢？
        # time.sleep(3)
        # 记录上一次到达的位置
        lastLocation = None
        distance = None
        start_time = time.time()
        count = 0
        # 移动至物体上方
        while True:
            # 取出目标物体的位置
            object_position_dict = object_xyz_queue.get()
            # 连续十次发现不了目标物体就放弃
            if object not in object_position_dict.keys():
                count += 1
                if count == 80:
                    return -1
                continue
            location = object_position_dict[object]
            if lastLocation is not None:
                distance = self.location_distance(lastLocation[:3], location[:3])
                if distance > 10:
                    start_time = time.time()

            if time.time() - start_time > 3:
                break
            target_rad = self.calculate_rotation_vector(
                robot.get_ee_pose()[0][:3], location[:3]
            ).tolist()
            # target_rad = self.point_at(A_pose=location, P_pose=robot.get_ee_pose()[1])[3:]
            print("target rad is: ", target_rad)

            target_position = (
                self.move_near_target(
                    robot.get_ee_pose()[0][:3], location[:3], distance=320
                )
                / 1000
            ).tolist()

            # # xy范围限制
            # quad_points = [(-347, 125), (-773, -278), (-462, -713), (13, -361)]
            # if self.is_point_in_convex_quad(location[:2],*quad_points) == False:
            #     continue
            # # z范围限制
            # if location[2]>360 or location[2]<10:
            #     continue
            # print("location", target_position + target_rad)
            if distance is None or distance > 10:
                print("move to ######################################")
                # self.positionQueue.put(
                #     [location[0] / 1000, location[1] / 1000, (location[2] + 350) / 1000, 2.9, -1.1, -0.005])
                self.positionQueue.put(target_position + target_rad)
            lastLocation = location
            # time.sleep(3)
            # break

        # distance = self.location_distance(robot.get_ee_pose()[0][:3], [location[0], location[1], (location[2] + 220)])
        # if distance > 20:
        #     return -1
        return 0

    def vertical_moveTo(self, object, object_xyz_queue, robot, init_pose):
        # 机械臂移动到目标位置之后，最大的等待时间
        wait_time = MVT_WAIT_TIME
        # # 松开抓手
        # #self.claw_agent.release(speed_percent=80, force_percent=50)
        # self.claw.release()
        # # 必须等抓手完全松开才能移动，否则会有意外发生，如何能使得抓手与机械臂串行化呢？
        # time.sleep(3)
        # 记录上一次到达的位置
        lastLocation = None
        distance = None
        start_time = time.time()
        # start_time = None
        count = 0
        # 移动至物体上方
        while True:
            # 取出目标物体的位置
            object_position_dict = object_xyz_queue.get()

            # 连续十次发现不了目标物体就放弃
            if object not in object_position_dict.keys():
                count += 1
                if count == 80:
                    return -1
                continue
            location = object_position_dict[object]

            # xy范围限制
            quad_points = RESTRICTION_POINTS
            if not self.is_point_in_convex_quad(location[:2], *quad_points):
                continue
            # z范围限制
            if location[2] > 360 + Z_LENGTH:
                continue
            if location[2] < 0 + Z_LENGTH:
                location[2] = 0 + Z_LENGTH

            if lastLocation is not None:
                distance = self.location_distance(lastLocation[:3], location[:3])
                # if distance >10:
                #     start_time = time.time()

            if time.time() - start_time > 10:
                # 将时间戳转换为本地时间的结构化时间
                local_time = time.localtime(start_time)
                hour = local_time.tm_hour
                minute = local_time.tm_min
                second = local_time.tm_sec
                time_str = f"{hour:02d}:{minute:02d}:{second:02d}"
                print("start_time:", time_str)

                # 将时间戳转换为本地时间的结构化时间
                local_time = time.localtime(time.time())
                hour = local_time.tm_hour
                minute = local_time.tm_min
                second = local_time.tm_sec
                time_str = f"{hour:02d}:{minute:02d}:{second:02d}"
                print("time.time():", time_str)

                print("总时间超时结束")
                break

            # print("location", [location[0] / 1000, location[1] / 1000, (location[2] + 300) / 1000] + init_pose[3:])
            # # 如果还没到目标点，那就移动过去
            # self.positionQueue.put([location[0] / 1000, location[1] / 1000, (location[2] + 300) / 1000] + init_pose[3:])
            if (
                distance is None or distance > MVT_OBJ_FOLLOW_MM
            ):  # 追目标阈值，目标移动大于这个距离之后就会让机械臂移动
                logger.info(f"vertical_moveTo 没到目标点, 距离: {distance}")
                # 如果还没到目标点，那就移动过去， Z 轴上加 400mm
                self.positionQueue.put(
                    [location[0] / 1000, location[1] / 1000, (location[2] + 350) / 1000]
                    + init_pose[3:]
                )
                # self.positionQueue.put(target_position + target_rad)

                # 开始计时，当机械臂到达目标点后，在固定时间内物体不动，那么就结束移动
                start_time = time.time()

                # 将时间戳转换为本地时间的结构化时间
                local_time = time.localtime(start_time)
                hour = local_time.tm_hour
                minute = local_time.tm_min
                second = local_time.tm_sec
                time_str = f"{hour:02d}:{minute:02d}:{second:02d}"
                # print("更新start_time:", time_str)
                # print("distance:",distance)
                # print("更新位置:", [location[0] / 1000, location[1] / 1000, (location[2] + 300) / 1000])

            if start_time is not None and time.time() - start_time > wait_time:
                # 将时间戳转换为本地时间的结构化时间
                local_time = time.localtime(start_time)
                hour = local_time.tm_hour
                minute = local_time.tm_min
                second = local_time.tm_sec
                time_str = f"{hour:02d}:{minute:02d}:{second:02d}"
                print("start_time:", time_str)

                # 将时间戳转换为本地时间的结构化时间
                local_time = time.localtime(time.time())
                hour = local_time.tm_hour
                minute = local_time.tm_min
                second = local_time.tm_sec
                time_str = f"{hour:02d}:{minute:02d}:{second:02d}"
                print("time.time():", time_str)

                print("到达后超时结束")
                break

            lastLocation = location
            # time.sleep(3)
            # break

        distance = self.location_distance(
            robot.get_ee_pose()[0][:3], [location[0], location[1], (location[2] + 300)]
        )
        # print("distance:", distance)
        # if distance > 20:
        #     return -1
        return 0

    def release(self, init_pose, robot):
        # 放下物体
        # self.claw_agent.release(speed_percent=80, force_percent=50)
        self.claw.release()
        time.sleep(2)
        # 如果发现现在高度比较低，就回到原始高度再回原始位置
        if robot.get_ee_pose()[1][2] < init_pose[2]:
            self.positionQueue.put(
                robot.get_ee_pose()[1][:2] + [init_pose[2]] + robot.get_ee_pose()[1][3:]
            )
            time.sleep(1)
        # go back
        self.positionQueue.put(init_pose)

        return 0

    import numpy as np

    def move_near_target(self, current_pos, target_pos, distance):
        """
        计算机械臂需要移动到的位置和姿态（保留指定距离）
        :param current_pos: 当前位置，格式为 [x, y, z]
        :param target_pos: 目标位置，格式为 [x, y, z]
        :param distance: 保留的距离（必须小于当前到目标的距离）
        :param reference_axis: 参考方向，默认为 z 轴 (0, 0, 1)
        :return: (新目标点, 旋转矢量)
        """
        current_pos = np.array(current_pos)
        target_pos = np.array(target_pos)

        # 计算方向向量
        direction = target_pos - current_pos
        current_distance = np.linalg.norm(direction)

        # if current_distance < 1e-6:
        #     raise ValueError("当前位置和目标位置重合")
        # if distance > current_distance:
        #     raise ValueError("保留距离不能大于当前位置到目标的实际距离")

        # 归一化方向向量
        unit_direction = direction / current_distance

        # 计算新目标点
        new_target = target_pos - unit_direction * distance

        return new_target

    def calculate_rotation_vector(
        self, current_pos, target_pos, reference_axis=np.array([0, 0, 1])
    ):
        """
        计算机械臂末端指向目标位置的旋转矢量
        :param current_pos: 机械臂末端当前位置，格式为 [x, y, z]
        :param target_pos: 目标位置，格式为 [x, y, z]
        :param reference_axis: 参考方向，默认为基坐标系的 z 轴 (0, 0, 1)
        :return: 旋转矢量，格式为 [rx, ry, rz]
        """
        # 计算从当前位置到目标位置的向量
        direction = np.array(target_pos) - np.array(current_pos)
        if np.linalg.norm(direction) < 1e-6:
            raise ValueError("当前位置和目标位置重合，无法计算方向")

        # 归一化目标方向向量
        target_direction = direction / np.linalg.norm(direction)

        # 计算旋转轴（叉积）
        rotation_axis = np.cross(reference_axis, target_direction)
        axis_norm = np.linalg.norm(rotation_axis)

        # 处理叉积为零的情况（方向与参考方向平行或反向）
        if axis_norm < 1e-6:
            # 方向与参考方向相同
            if np.dot(reference_axis, target_direction) > 0:
                return np.zeros(3)
            # 方向与参考方向相反
            else:
                # 选择绕任意垂直于参考方向的轴旋转 180 度（例如 x 轴）
                return np.array([np.pi, 0.0, 0.0])

        # 归一化旋转轴
        rotation_axis = rotation_axis / axis_norm

        # 计算旋转角度
        cos_theta = np.dot(reference_axis, target_direction)
        theta = np.arccos(np.clip(cos_theta, -1.0, 1.0))  # 避免浮点误差

        # 合成旋转矢量
        rotation_vector = theta * rotation_axis
        return rotation_vector

    def get_grip_coord(self, robot, object, realtime_object_bbox_queue):
        # 取出目标物体的实时边界框
        realTimeBbox = realtime_object_bbox_queue.get()[object]

        # color_image_path1 = "./database/photo/color1.png"
        # color_image_path2 = "./database/photo/color2.png"
        color_image_path1 = f"{CURRENT_DIR}/database/photo/color1.png"
        color_image_path2 = f"{CURRENT_DIR}/database/photo/color2.png"

        # 保存当前帧为图像
        color_images = self.cameras.get_all_color_images()
        color_image1 = color_images[MAIN_CAMERA]
        # 保存为图像文件
        cv2.imwrite(color_image_path1, color_image1)
        # color_image2 = color_images[SECONDARY_CAMERA]
        # # 保存为图像文件
        # cv2.imwrite(color_image_path2, color_image2)

        # depth_image_path1 = "./database/photo/depth1.png"
        # depth_image_path2 = "./database/photo/depth2.png"
        depth_image_path1 = f"{CURRENT_DIR}/database/photo/depth1.png"
        depth_image_path2 = f"{CURRENT_DIR}/database/photo/depth2.png"

        # 保存当前帧为图像
        # 由于深度图估计不准确，所以连续找10帧取均值
        depth_image1_list = []
        depth_image2_list = []

        for i in range(10):
            depth_images = self.cameras.get_all_depth_images()
            depth_image1_list.append(depth_images[MAIN_CAMERA])
            # depth_image2_list.append(depth_images[SECONDARY_CAMERA])

        depth_image1 = np.mean(depth_image1_list, axis=0, dtype="uint16")
        # depth_image2 = np.mean(depth_image2_list, axis=0, dtype="uint16")
        # 保存为图像文件
        cv2.imwrite(depth_image_path1, depth_image1)
        # cv2.imwrite(depth_image_path2, depth_image2)

        # 相机->机械臂基座 的齐次变换矩阵 T_{B<-C}
        # cam_to_base = np.array([[-7.57697674e-01, -4.56263480e-01, 4.66602477e-01, -7.93623865e+02],
        #                         [-6.52473693e-01, 5.44011993e-01, -5.27568983e-01, 3.15062302e+01],
        #                         [-1.31268837e-02, -7.04183632e-01, -7.09896540e-01, 5.63078632e+02],
        #                         [0.00000000e+00, 0.00000000e+00, 0.00000000e+00, 1.00000000e+00]])
        cam_to_base = self.cameras.cameras[MAIN_CAMERA].transform_mat

        # 调用函数，获得物体相对于机械臂基座的变换
        pose = robot.get_ee_pose()[1]

        pose_vec = compute_object_pose_in_base(
            pose[:3],
            self.euler_to_rotation_matrix(pose[3], pose[4], pose[5]),
            np.linalg.inv(cam_to_base),
        )

        rotation = self.euler_to_rotation_matrix(pose_vec[3], pose_vec[4], pose_vec[5])[
            :3, 2
        ]

        # color_paths = [color_image_path1, color_image_path2]
        # depth_paths = [depth_image_path1, depth_image_path2]

        # response = upload_multiple_images("http://192.168.50.13:19788",
        #                          color_paths,
        #                          depth_paths,
        #                          int((realTimeBbox[0] + realTimeBbox[2])/2),
        #                          int((realTimeBbox[1] + realTimeBbox[3])/2),
        #                          self.cameras.cameras[MAIN_CAMERA],
        #                          rotation.tolist(),
        #                          )
        # 选五个点，中上下左右
        w = realTimeBbox[2] - realTimeBbox[0]
        h = realTimeBbox[3] - realTimeBbox[1]
        coords = [
            [
                int((realTimeBbox[0] + realTimeBbox[2]) / 2),
                int((realTimeBbox[1] + realTimeBbox[3]) / 2),
            ],
            [
                int(realTimeBbox[0] + w / 4),
                int((realTimeBbox[1] + realTimeBbox[3]) / 2),
            ],
            [
                int(realTimeBbox[0] + w * 3 / 4),
                int((realTimeBbox[1] + realTimeBbox[3]) / 2),
            ],
            [
                int((realTimeBbox[0] + realTimeBbox[2]) / 2),
                int(realTimeBbox[1] + h / 4),
            ],
            [
                int((realTimeBbox[0] + realTimeBbox[2]) / 2),
                int(realTimeBbox[1] + h * 3 / 4),
            ],
        ]
        response = upload_images_by_rule(
            # "http://192.168.50.13:19888",
            "http://127.0.0.1:8889",
            color_image_path1,
            depth_image_path1,
            coords,
            self.cameras.cameras[MAIN_CAMERA],
            rotation.tolist(),
        )
        if response is None:
            logger.error("从 grespnet 服务器获取结果失败")
            return None

        # response = upload_images("http://192.168.50.13:19888",
        #                          color_image_path1,
        #                          depth_image_path1,
        #                          int((realTimeBbox[0] + realTimeBbox[2])/2),
        #                          int((realTimeBbox[1] + realTimeBbox[3])/2),
        #                          self.cameras.cameras[MAIN_CAMERA],
        #                          rotation.tolist(),
        #                          )

        if (realTimeBbox[2] - realTimeBbox[0]) < 50 and (
            realTimeBbox[3] - realTimeBbox[1]
        ) < 50:
            # bias = [-25, -20, 0]
            # bias = [80, 0, 0]
            bias = SMALL_OBJ_BIAS
        else:
            # bias = [15, -15, 0]
            # bias = [-30, -40, 0]
            # bias = [50, 0, 0]
            bias = BIG_OBJ_BIAS

        response[0] = response[0] + bias[0]
        response[1] = response[1] + bias[1]

        print("加完bias后的位置：", response)

        return response

    def request_placement_height(self, color_image_path, depth_image_path, data):
        """
        Request the placement height calculation from the API
        Args:
            color_image_path: str, path to the color image
            depth_image_path: str, path to the depth image
            data: dict, data to be sent to the API
        Returns:
            response: requests.Response, response from the API
        """
        # Open and convert color image to bytes
        with Image.open(color_image_path) as color_img:
            color_bytes = io.BytesIO()
            color_img.save(color_bytes, format="PNG")
            color_bytes = color_bytes.getvalue()

        # Load depth image as numpy array and save as .npy
        depth_img = np.array(Image.open(depth_image_path))
        print(depth_img.shape)

        depth_img[depth_img > 1200] = 0
        depth_bytes = io.BytesIO()
        np.save(depth_bytes, depth_img)
        depth_bytes = depth_bytes.getvalue()

        # Prepare files and params
        files = {
            "color_image": ("color.png", color_bytes, "image/png"),
            "depth_image": ("depth.npy", depth_bytes, "application/octet-stream"),
        }

        # Make the request for placement height calculation
        ## Check if data contains target coordinates for placement height calculation
        # Check if data contains pixel coordinates for placement height calculation
        if not all(key in data for key in ["pixel_x", "pixel_y"]):
            print(
                "Warning: Missing pixel coordinates (pixel_x, pixel_y) for placement height calculation"
            )
            return None
        response = requests.post(
            "http://192.168.50.13:19800/calculate_placement_height",
            files=files,
            data=data,
        )

        return response

    def euler_to_rotation_matrix(self, alpha, beta, gamma):
        """
        将ZYX顺序的欧拉角转换为旋转矩阵
        """
        # 绕Z轴旋转
        Rz = np.array(
            [
                [np.cos(alpha), -np.sin(alpha), 0],
                [np.sin(alpha), np.cos(alpha), 0],
                [0, 0, 1],
            ]
        )

        # 绕Y轴旋转
        Ry = np.array(
            [
                [np.cos(beta), 0, np.sin(beta)],
                [0, 1, 0],
                [-np.sin(beta), 0, np.cos(beta)],
            ]
        )

        # 绕X轴旋转
        Rx = np.array(
            [
                [1, 0, 0],
                [0, np.cos(gamma), -np.sin(gamma)],
                [0, np.sin(gamma), np.cos(gamma)],
            ]
        )

        # 组合旋转矩阵（Z-Y-X顺序）
        R = Rz @ Ry @ Rx
        return R

    def rotate_around_end_effector_z(self, pose_mm):
        # 分离位置（毫米）和旋转（轴角）
        position_mm = np.array(pose_mm[:3])
        rotation_axis_angle = np.array(pose_mm[3:6])

        # 转换位置到米
        # position_m = position_mm / 1000.0

        # 创建原始旋转对象并获取旋转矩阵
        original_rot = R.from_rotvec(rotation_axis_angle)
        R_original = original_rot.as_matrix()

        # 获取当前末端坐标系z轴方向（单位向量）
        current_z = original_rot.apply([0, 0, 1])
        current_z_normalized = current_z / np.linalg.norm(current_z)

        # 使用罗德里格斯公式构建绕当前z轴旋转180度的矩阵
        theta = np.pi  # 180度
        K = np.array(
            [
                [0, -current_z_normalized[2], current_z_normalized[1]],
                [current_z_normalized[2], 0, -current_z_normalized[0]],
                [-current_z_normalized[1], current_z_normalized[0], 0],
            ]
        )
        R_z_local = (
            np.eye(3) * np.cos(theta)
            + (1 - np.cos(theta)) * np.outer(current_z_normalized, current_z_normalized)
            + np.sin(theta) * K
        )

        # 组合旋转矩阵：先原始旋转，再绕局部z轴旋转
        combined_matrix = R_original @ R_z_local

        # 转换为轴角形式
        combined_rot = R.from_matrix(combined_matrix)
        new_rotvec = combined_rot.as_rotvec()

        # 返回新的六元组（位置单位米，旋转轴角保持不变格式）
        return (*position_mm, *new_rotvec)

    def rotate_around_end_effector_z_new(self, pose):
        """
        Transfer the orientation of the rotation matrix from graspnet, transfer X and Z
           Input:
               T_origin: numpy.ndarray, HxW = 3x3
                   The original rotation from graspnet

           Output:
               T_transferred: numpy.ndarray, HxW = 3x3
                   Transferred rotation matrix, which points to Z axis
        """
        T_frame7 = np.array([[-1, 0, 0], [0, -1, 0], [0, 0, 1]])

        T_frame7_inverse = np.array([[-1, 0, 0], [0, -1, 0], [0, 0, 1]])

        position = pose[:3]
        orientation = pose[3:]

        rvec, _ = cv2.Rodrigues(orientation)

        rvec_flipped = rvec @ T_frame7

        orientation_flipped, _ = cv2.Rodrigues(rvec_flipped)

        print("final result is: ", position, orientation_flipped)

        res_pose = []

        return np.array(position.tolist() + orientation_flipped.reshape(3).tolist())

    def axis_angle_difference(self, cur_pose, pose):
        """计算两个轴角表示的旋转角度差"""
        x1, y1, z1, rx1, ry1, rz1 = cur_pose
        x2, y2, z2, rx2, ry2, rz2 = pose
        # 轴角转换为旋转矩阵
        rvec_A = np.array([rx1, ry1, rz1])  # 旋转向量 A
        rvec_B = np.array([rx2, ry2, rz2])  # 旋转向量 B

        R_A, _ = cv2.Rodrigues(rvec_A)  # 计算旋转矩阵
        R_B, _ = cv2.Rodrigues(rvec_B)

        # 计算相对旋转矩阵 R_B R_A^{-1}
        R_delta = R_B @ np.linalg.inv(R_A)

        # 计算旋转角度差（trace 方法）
        theta_diff = np.arccos((np.trace(R_delta) - 1) / 2)

        # 防止浮点误差导致的 NaN
        theta_diff = np.clip(theta_diff, 0, np.pi)

        return theta_diff  # 角度差，单位：弧度


if __name__ == "__main__":
    from Step_output.realEnv.realRobots.universalRobotics.ur5RobotAgent import (
        ur5RobotAgent,
    )

    robot = ur5RobotAgent()
    # object_xyz_queue = queue.Queue()
    # object_detector = ObjectDetector()
    # 初始化物体检测的线程
    # object_detector_thread = Thread(target=object_detector.run, args=(object_xyz_queue,))
    # 启动线程，监听语音，并往消息队列里面写入物体坐标字典
    # object_detector_thread.start()
    executor = InstructionExecutor(None, None)
    # executor.instruction_execute(['moveTo'], ['apple'], object_xyz_queue, robot)

    A_pose = [-0.422, -0.304, 0.05, 0.0, 0.0, 0.0]
    current_robot_pose = robot.get_ee_pose()[1]
    rot_new = executor.calculate_rotation_vector(
        current_pos=current_robot_pose[:3], target_pos=A_pose[:3]
    )
    # P_new = executor.point_at(A_pose, robot.get_ee_pose()[1])
    print(rot_new)
