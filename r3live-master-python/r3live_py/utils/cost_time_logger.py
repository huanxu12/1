from __future__ import annotations

import os
from typing import Dict


class CostTimeLogger:
    """轻量版 cost time 统计，格式与 C++ `Cost_time_logger` 对齐。"""

    def __init__(self, out_path: str, *, append: bool = False, delimiter: str = ":") -> None:
        self._out_path = out_path
        out_dir = os.path.dirname(out_path)
        if out_dir and not os.path.isdir(out_dir):
            os.makedirs(out_dir, exist_ok=True)
        mode = "a" if append else "w"
        self._fp = open(out_path, mode, encoding="utf-8")
        self._records: Dict[str, float] = {}
        self._delimiter = delimiter

    def record(self, name: str, value: float) -> None:
        self._records[name] = float(value)

    def flush(self) -> None:
        if not self._records:
            return
        line = " ".join(f"{key}{self._delimiter}{val:.3f}" for key, val in self._records.items())
        self._fp.write(line + "\n")
        self._fp.flush()
        self._records.clear()

    def close(self) -> None:
        try:
            self.flush()
            self._fp.close()
        except Exception:
            pass

    def __del__(self):
        self.close()
