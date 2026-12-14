"""Link the real CAN producer entry and inject mutex contention."""
from pathlib import Path
import os
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
paths = ['Self_core', 'Self_core/App/Config', 'Self_core/App/Contracts',
         'Self_core/App/Runtime', 'Self_core/App/Modules/can',
         'Self_core/App/Modules/can/internal', 'Self_core/App/Modules/health',
         'Self_core/Os/FreeRTOS', 'Self_core/Os/Port', 'Self_core/Lib/Lib_math',
         'Self_core/Lib/Lib_Typedef',
         'Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2']
sources = ['tests/can/test_submit.c',
           'Self_core/App/Modules/can/app_core_protocol.c',
           'Self_core/Lib/Lib_math/lib_math.c']
with tempfile.TemporaryDirectory() as work:
    binary = str(Path(work) / 'submit.exe')
    subprocess.run([os.environ.get('HOST_CC', 'gcc'), '-std=c11', '-Wall', '-Wextra', '-Werror',
                    '-DCURRENT_ROBOT=ROBOT_SENTRY', '-DCURRENT_BOARD=BOARD_CHASSIS',
                    '-mno-ms-bitfields', '-ffunction-sections', '-fdata-sections',
                    *['-I' + str(root / p) for p in paths], *[str(root / p) for p in sources],
                    '-Wl,--gc-sections', '-lm', '-o', binary], check=True)
    subprocess.run([binary], check=True)
