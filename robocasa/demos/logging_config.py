import logging
from logging.handlers import RotatingFileHandler
from pathlib import Path

LOG_FILE = Path("log_demo_dishwasher.log")

def setup_logging():
    logger = logging.getLogger("myapp")
    logger.setLevel(logging.INFO)

    if logger.handlers:
        # Prevent duplicate handlers if imported multiple times
        return logger

    handler = RotatingFileHandler(
        LOG_FILE,
        maxBytes=5 * 1024 * 1024,
        backupCount=5
    )

    formatter = logging.Formatter(
        "%(asctime)s | %(levelname)s | %(name)s | %(message)s"
    )
    handler.setFormatter(formatter)

    logger.addHandler(handler)
    logger.propagate = False

    return logger
