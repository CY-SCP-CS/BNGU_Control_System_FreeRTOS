"""Compile the target, logging and UI headers without firmware or hardware."""
from pathlib import Path
import os
import subprocess
import unittest

CORE = Path(__file__).resolve().parents[2] / "Self_core"
BOARD = "CURRENT_BOARD=BOARD_CHASSIS"
ROBOT = "CURRENT_ROBOT=ROBOT_SENTRY"


class ProjectConfigTests(unittest.TestCase):
    def check(self, *defines, header="project_cfg.h", body="", error=None):
        result = subprocess.run(
            [os.environ.get("HOST_CC", "gcc"), "-std=c11", "-fsyntax-only", "-x", "c",
             "-I" + str(CORE), *["-D" + d for d in defines], "-"],
            cwd=CORE, input=f'#include "{header}"\n' + body,
            capture_output=True, text=True, encoding="utf-8", errors="replace")
        if error is None:
            self.assertEqual(result.returncode, 0, result.stderr)
        else:
            self.assertNotEqual(result.returncode, 0, defines)
            self.assertIn(error, result.stderr)

    def test_independent_ids(self):
        self.check(ROBOT, BOARD, body="""
            _Static_assert(CURRENT_ROBOT == 0, "vehicle ID");
            _Static_assert(CURRENT_BOARD == 0 && BOARD_GIMBAL == 1, "board IDs");
            #if defined(APP_LOG_VOFA) || defined(APP_UI_MODE) || defined(IMU_AHRS_ALGORITHM)
            #error "Module settings leaked into project_cfg.h"
            #endif
        """)
        self.check(ROBOT, "CURRENT_BOARD=BOARD_GIMBAL", body="""
            _Static_assert(CURRENT_BOARD == 1 && CURRENT_ROBOT == 0, "independent IDs");
        """)

    def test_missing_or_unknown_target(self):
        self.check(ROBOT, error="Missing CURRENT_BOARD")
        self.check(BOARD, error="Missing CURRENT_ROBOT")
        self.check(BOARD, "CURRENT_ROBOT=2", error="Unsupported CURRENT_ROBOT")
        self.check(ROBOT, "CURRENT_BOARD=7", error="Unsupported CURRENT_BOARD")
        self.check(BOARD, "CURRENT_ROBOT=ROBOT_UNKNOWN", error="ROBOT_UNKNOWN")
        self.check(ROBOT, "CURRENT_BOARD=BOARD_CHASIS", error="BOARD_CHASIS")

    def test_log_options(self):
        header = "App/Modules/log/app_log_config.h"
        self.check(header=header, body="""
            _Static_assert(APP_LOG_VOFA == 0 && APP_LOG_MIN_LEVEL == 1 &&
                           APP_LOG_MEMORY_DETAIL == 0, "log defaults");
        """)
        self.check("APP_LOG_VOFA=1", header=header, body='_Static_assert(APP_LOG_VOFA == 1, "VOFA");')
        for name, value in (("APP_LOG_VOFA", 2), ("APP_LOG_MIN_LEVEL", 4),
                            ("APP_LOG_MEMORY_DETAIL", 2)):
            self.check(f"{name}={value}", header=header, error=name + " must be")
        self.check("APP_LOG_VOFA=TYPO", header=header, error="TYPO")

    def test_ui_options(self):
        header = "App/Modules/ui/app_ui_config.h"
        self.check(BOARD, ROBOT, header=header, body='_Static_assert(APP_UI_MODE == 0, "UI default");')
        for mode in (1, 2):
            self.check(BOARD, ROBOT, f"APP_UI_MODE={mode}", header=header,
                       body=f'_Static_assert(APP_UI_MODE == {mode}, "UI mode");')
        self.check(BOARD, ROBOT, "APP_UI_MODE=3", header=header, error="Unsupported APP_UI_MODE")
        self.check(BOARD, ROBOT, "APP_UI_MODE=TYPO", header=header, error="TYPO")
        self.check("CURRENT_BOARD=BOARD_GIMBAL", ROBOT, "APP_UI_MODE=1",
                   header=header, error="Referee UI requires BOARD_CHASSIS")


if __name__ == "__main__":
    unittest.main()
