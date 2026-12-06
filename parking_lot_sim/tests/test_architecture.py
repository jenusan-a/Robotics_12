"""Package boundaries: work packages are independent, and only the integration layer joins them."""

import ast
from pathlib import Path
import unittest

PACKAGE = Path(__file__).resolve().parents[1]/"parking_system"
WORK_PACKAGES = sorted(p.name for p in PACKAGE.iterdir() if p.name.startswith("wp") and p.is_dir())
ROS_MODULES = {"rclpy", "tf2_ros", "launch", "launch_ros", "ament_index_python", "message_filters"}
# The evaluator scores runs against WP1's simulator ground truth; nothing that drives the robot may.
ALLOWED_EXTRA = {"wp4_evaluation": {"wp1_simulation"}}


def imports(path):
    """(package-relative module, top-level name) for every import in the file, at any depth."""
    here = path.relative_to(PACKAGE).parent.parts
    found = []
    for node in ast.walk(ast.parse(path.read_text())):
        if isinstance(node, ast.Import):
            found += [name.name for name in node.names]
        elif isinstance(node, ast.ImportFrom):
            if node.level:
                base = list(here[:len(here)-node.level+1])
                module = ".".join(base + ([node.module] if node.module else []))
                found.append("parking_system." + module if module else "parking_system")
            else:
                found.append(node.module)
    return found


def package_of(module):
    parts = module.split(".")
    return parts[1] if parts[0] == "parking_system" and len(parts) > 1 else None


class ArchitectureTests(unittest.TestCase):
    def modules(self, package):
        return sorted((PACKAGE/package).rglob("*.py"))

    def test_work_packages_import_only_common_and_themselves(self):
        for package in WORK_PACKAGES:
            allowed = {package, "common"} | ALLOWED_EXTRA.get(package, set())
            for path in self.modules(package):
                for module in imports(path):
                    used = package_of(module)
                    with self.subTest(file=str(path.relative_to(PACKAGE)), imports=module):
                        self.assertTrue(used is None or used in allowed)

    def test_common_depends_on_no_work_package(self):
        for path in self.modules("common"):
            for module in imports(path):
                with self.subTest(file=path.name, imports=module):
                    self.assertIn(package_of(module), (None, "common"))

    def test_only_integration_talks_to_ros(self):
        for package in ["common", *WORK_PACKAGES]:
            for path in self.modules(package):
                for module in imports(path):
                    top = module.split(".")[0]
                    with self.subTest(file=str(path.relative_to(PACKAGE)), imports=module):
                        self.assertFalse(top in ROS_MODULES or top.endswith("_msgs"))

    def test_rules_see_the_known_imports(self):
        # Guard against the checks passing vacuously.
        mission = imports(PACKAGE/"integration/mission.py")
        self.assertIn("rclpy", mission)
        self.assertIn("parking_system.wp2_space_assessment.assessment", mission)
        self.assertIn("parking_system.common.geometry", imports(PACKAGE/"wp2_space_assessment/assessment.py"))


if __name__ == "__main__":
    unittest.main()
