import argparse

from srv.common.config import load_config
from srv.common.logging import setup_logger
from srv.common.lifecycle import write_pid_file, cleanup_pid_file

from .server import FoundationPoseServer


def main():
    parser = argparse.ArgumentParser(description="FoundationPose ZMQ Server")
    parser.add_argument("--config", default="config/foundation_pose.yaml", help="YAML config path")
    parser.add_argument("--port", type=int, default=None, help="override server port")
    args = parser.parse_args()

    cfg = load_config(args.config)
    if args.port is not None:
        cfg["server"]["port"] = args.port

    pid_file = cfg.get("server", {}).get("pid_file", "")
    if pid_file:
        write_pid_file(pid_file)

    logger = setup_logger(
        "foundation_pose",
        cfg.get("logging", {}).get("file", ""),
        cfg.get("logging", {}).get("level", "INFO"),
    )
    logger.info("starting FoundationPose server on port %s", cfg["server"]["port"])

    server = FoundationPoseServer(cfg)
    server.run()

    cleanup_pid_file(pid_file)
    logger.info("server stopped")


if __name__ == "__main__":
    main()
