import importlib.util
import os
import shutil
import subprocess
import sys
import tempfile
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


@unittest.skipUnless(
    importlib.util.find_spec("setuptools") and
    os.path.exists(os.path.join(ROOT, "setup.py")), "needs setuptools")
class SdistVersionTests(unittest.TestCase):
    def test_version_of_the_source_package(self):
        """The version doesn't depend on the CI of who installs the package."""
        environment = {k: v for k, v in os.environ.items()
                       if not k.startswith("GITHUB_")}
        with tempfile.TemporaryDirectory() as folder:
            for name in ("setup.py", "README.md"):
                shutil.copy(os.path.join(ROOT, name), folder)
            os.mkdir(os.path.join(folder, "elm"))
            shutil.copy(os.path.join(ROOT, "elm", "__version__.py"),
                        os.path.join(folder, "elm"))
            with open(os.path.join(folder, "PKG-INFO"), "w") as pkg_info:
                pkg_info.write("Metadata-Version: 2.4\n"
                               "Name: ELM327-emulator\n"
                               "Version: 9.8.7.post6\n\nText\n")
            for variables in ({}, {"GITHUB_RUN_NUMBER": "60"}):
                output = subprocess.run(
                    [sys.executable, "setup.py", "--version"], cwd=folder,
                    env={**environment, **variables}, check=True,
                    stdout=subprocess.PIPE, stderr=subprocess.DEVNULL).stdout
                self.assertEqual(output.decode().split()[-1], "9.8.7.post6")


if __name__ == "__main__":
    unittest.main()
