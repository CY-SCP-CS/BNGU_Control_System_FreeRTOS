"""Read-only checks for the shared uVision project. No MDK installation required."""
from pathlib import Path
import json
import unittest
from xml.etree import ElementTree as ET

ROOT = Path(__file__).resolve().parents[2]
PROJECT = ROOT / "MDK-ARM/BNGU_Control_System_FreeRTOS.uvprojx"
BOARDS = {"Sentry_Chassis": "CHASSIS", "Sentry_Gimbal": "GIMBAL"}


def project_path(value):
    path = Path(value.replace("\\", "/"))
    if path.is_absolute() or ":" in value:
        raise ValueError(f"Machine-specific path: {value}")
    return (PROJECT.parent / path).resolve().relative_to(ROOT).as_posix()


def active_sources(target):
    result = []
    for group in target.findall("Groups/Group"):
        if group.findtext("GroupOption/CommonProperty/IncludeInBuild") == "0":
            continue
        for file in group.findall("Files/File"):
            if file.findtext("FileOption/CommonProperty/IncludeInBuild") != "0":
                result.append(project_path(file.findtext("FilePath")))
    return result


def check_manifest(directory):
    """Cross-check the public project against an independently configured CMake inventory."""
    manifest = json.loads((directory / "self_core_manifest.json").read_text(encoding="utf-8"))
    board = manifest["board"]
    target = next(t for t in ET.parse(PROJECT).findall("Targets/Target")
                  if BOARDS[t.findtext("TargetName")] == board)
    actual = {name for name in active_sources(target) if name.startswith("Self_core/")}
    expected = set(manifest["sources"])
    if actual != expected:
        raise ValueError(f"{board}: missing in Keil {sorted(expected-actual)}, "
                         f"extra in Keil {sorted(actual-expected)}")


class SharedProjectTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.doc = ET.parse(PROJECT)
        cls.targets = cls.doc.findall("Targets/Target")

    def test_target_names_and_rte(self):
        self.assertCountEqual([t.findtext("TargetName") for t in self.targets], BOARDS.keys())
        self.assertCountEqual([t.get("name") for t in self.doc.findall(".//targetInfo")],
                              BOARDS.keys())

    def test_same_tree_and_unique_files(self):
        # uVision merges groups by position, so a different order can duplicate objects.
        def tree(t):
            return [(g.findtext("GroupName"), [f.text for f in g.iter("FilePath")])
                    for g in t.findall("Groups/Group")]
        for target in self.targets:
            self.assertEqual(tree(target), tree(self.targets[0]))
            files = [project_path(node.text) for node in target.iter("FilePath")]
            self.assertEqual(len(files), len(set(files)))
            for path in files:
                self.assertTrue((ROOT / path).is_file(), path)

    def test_target_configuration(self):
        for target in self.targets:
            name = target.findtext("TargetName")
            board = BOARDS[name]
            with self.subTest(target=name):
                self.assertEqual(target.findtext("uAC6"), "1")
                common = target.find("TargetOption/TargetCommonOption")
                self.assertEqual(common.findtext("OutputName"), name)
                for field, folder in [("OutputDirectory", "Objects"), ("ListingPath", "Listings")]:
                    self.assertEqual(project_path(common.findtext(field)), f"MDK-ARM/{folder}/{name}")
                c = target.find(".//Cads/VariousControls")
                values = [v.strip() for v in c.findtext("Define").split(",")]
                self.assertEqual([v for v in values if v.startswith("CURRENT_ROBOT=")],
                                 ["CURRENT_ROBOT=ROBOT_SENTRY"])
                self.assertEqual([v for v in values if v.startswith("CURRENT_BOARD=")],
                                 ["CURRENT_BOARD=BOARD_" + board])
                self.assertFalse(any(v.startswith(("APP_LOG_VOFA=", "APP_UI_MODE=")) for v in values))
                for inc in c.findtext("IncludePath").split(";"):
                    self.assertTrue((ROOT / project_path(inc)).is_dir(), inc)
                sources = active_sources(target)
                self.assertTrue(any("/portable/GCC/ARM_CM4F/port.c" in s for s in sources))
                for section in ("Chassis", "Gimbal"):
                    self.assertEqual(any(f"/Sentry/{section}/" in s for s in sources),
                                     section.upper() == board)


if __name__ == "__main__":
    unittest.main()
