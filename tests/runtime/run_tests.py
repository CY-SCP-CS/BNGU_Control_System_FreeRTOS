"""Native scheduling and health regressions using CMSIS test doubles."""
from pathlib import Path
import os
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
core = root / "Self_core"
includes = [core / p for p in (".", "App/Config", "App/Runtime", "App/Runtime/internal",
            "App/Modules/health", "App/Modules/health/internal", "Os/FreeRTOS",
            "Os/Port", "Lib/Lib_math")]
includes.append(root / "Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2")
sources = [core / p for p in ("App/Runtime/app_tasks.c", "App/Runtime/app_rtos.c",
           "App/Modules/health/app_task_health.c", "Lib/Lib_math/lib_periodic.c")]
with tempfile.TemporaryDirectory() as work:
    exe = Path(work) / "runtime.exe"
    subprocess.run([os.environ.get("HOST_CC", "gcc"), "-Wall", "-Wextra", "-Werror",
                    "-std=c11", "-DCURRENT_ROBOT=ROBOT_SENTRY", "-DCURRENT_BOARD=BOARD_CHASSIS",
                    *["-I" + str(p) for p in includes], *sources,
                    Path(__file__).with_name("test_scheduler.c"), "-o", exe], check=True)
    subprocess.run([exe], check=True)
