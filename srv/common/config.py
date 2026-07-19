import os
import yaml
from pathlib import Path


def _is_url(value: str) -> bool:
    return value.startswith(("http://", "https://", "tcp://"))


def _expand_paths(cfg: dict, prefix: str = ""):
    for key, value in cfg.items():
        full_key = f"{prefix}.{key}" if prefix else key
        if isinstance(value, str) and ("/" in value or "~" in value) and not _is_url(value):
            cfg[key] = str(Path(value).expanduser().resolve())
        elif isinstance(value, dict):
            _expand_paths(value, full_key)


def _apply_env_overrides(cfg: dict, prefix: str = ""):
    for key, value in cfg.items():
        full_key = f"{prefix}.{key}" if prefix else key
        env_key = "MAGPIE_" + full_key.replace(".", "_").upper()
        env_val = os.environ.get(env_key)
        if env_val is not None:
            if isinstance(value, bool):
                env_val = env_val.lower() in ("1", "true", "yes")
            elif isinstance(value, int):
                env_val = int(env_val)
            elif isinstance(value, float):
                env_val = float(env_val)
            cfg[key] = env_val
        elif isinstance(value, dict):
            _apply_env_overrides(value, full_key)


def load_config(yaml_path: str) -> dict:
    with open(yaml_path) as f:
        cfg = yaml.safe_load(f)
    _expand_paths(cfg)
    _apply_env_overrides(cfg)
    return cfg
