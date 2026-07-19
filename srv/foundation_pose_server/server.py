import json
import logging
import time

import zmq

from .handler import Handler
from .session import SessionManager
from srv.common.lifecycle import GracefulKiller

logger = logging.getLogger(__name__)


class FoundationPoseServer:
    def __init__(self, config: dict):
        self.config = config
        self.port = config["server"]["port"]
        self.ctx = zmq.Context()
        self.socket = self.ctx.socket(zmq.REP)
        self.socket.setsockopt(zmq.LINGER, config["server"].get("zmq_linger", 1000))
        self.manager = SessionManager(config["session"])
        self.handler = Handler(self.manager, config)

    def run(self):
        self.manager.init_models(self.config)
        self.socket.bind(f"tcp://*:{self.port}")
        killer = GracefulKiller()
        logger.info("FoundationPose server listening on port %s", self.port)

        last_cleanup = time.time()
        while killer.running:
            try:
                if self.socket.poll(timeout=1000):
                    raw = self.socket.recv_string()
                    msg = json.loads(raw)
                    response = self.handler.dispatch(msg)
                    self.socket.send_string(json.dumps(response, default=str))
            except zmq.error.Again:
                pass
            except Exception as e:
                logger.exception("error in main loop")
                try:
                    self.socket.send_string(json.dumps({"status": "error", "error": str(e)}))
                except Exception:
                    pass

            if time.time() - last_cleanup > 60:
                self.manager.cleanup_expired()
                last_cleanup = time.time()

        logger.info("shutting down...")
        self.shutdown()

    def shutdown(self):
        for sid in list(self.manager._sessions.keys()):
            self.manager.reset(sid)
        self.socket.close()
        self.ctx.term()
        logger.info("shutdown complete")
