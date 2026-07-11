【问题症状】
  系统频繁卡顿，操作响应迟缓。

【诊断结论】
  机械硬盘 I/O 被完全占满，I/O 压力持续在 87-92%。

【根本原因】
  1. tracker-miner-fs-3 (GNOME 文件索引) 全盘扫描  — 占 I/O 约 90%
  2. reverse-ssh (autossh SSH 隧道) 每 5 秒重连失败  — 狂刷日志+反复 fork

【已执行操作】
  1. tracker-miner-fs-3: 进程已终止 + systemd mask 禁用
     → mask 到 /dev/null，重启后也不会自动启动
  2. reverse-ssh: 进程已终止 + systemd mask 禁用
      → mask 到 /dev/null，重启后也不会自动启动
      → 原配置: autossh -R 17654:127.0.0.1:7890 bodyai2@192.168.10.242
      → 失败原因: Permission denied (publickey,password)
      → 如需恢复，重新配置 SSH 密钥后执行:
        systemctl --user unmask reverse-ssh.service
        然后重新创建服务文件并 enable

【效果】
  处理前: I/O wait 22-65%, I/O pressure ~90%
  处理后: I/O wait 0%, 系统恢复流畅

【其他发现的进程（仅供参考）】
  - awesun: 第三方远程桌面，有后台 I/O 开销，不需要可卸载
  - packagekitd: Ubuntu 包管理后台，正常系统服务
  - systemd-tmpfiles: 临时文件清理，正常系统服务