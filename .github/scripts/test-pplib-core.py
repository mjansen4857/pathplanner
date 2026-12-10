"""Build command-free Java and C++ GradleRIO consumers and run them on a GUI path."""

import argparse
from pathlib import Path
import shutil
import subprocess
import tempfile

parser = argparse.ArgumentParser()
parser.add_argument("release", type=Path)
parser.add_argument("platform", choices=["linuxx86-64", "osxuniversal"])
args = parser.parse_args()
root = Path(__file__).resolve().parents[2]
release = args.release.resolve()
fixture = root / "pathplannerlib/core/src/test/resources/pathplanner/paths/Branching.path"
wrapper = root / "pathplannerlib/gradlew"

with tempfile.TemporaryDirectory() as temporary:
    for language in ["java", "cpp"]:
        project = Path(temporary) / language
        template = root / "examples" / language
        project.mkdir()
        for filename in ["build.gradle", "settings.gradle"]:
            shutil.copy(template / filename, project)
        shutil.copytree(template / ".wpilib", project / ".wpilib")
        vendors = project / "vendordeps"
        vendors.mkdir()
        shutil.copy(release / "PathPlannerLibCore.json", vendors)
        gradle = [str(wrapper), f"-PpathplannerRepo={release / 'repo'}", "--console=plain"]
        if language == "java":
            source = project / "src/main/java/frc/robot/Main.java"
            source.parent.mkdir(parents=True)
            source.write_text(
                """package frc.robot;
import com.pathplanner.lib.path.PathPlannerPath;
import java.nio.file.Path;

public class Main {
    public static void main(String[] args) throws Exception {
        var path = PathPlannerPath.fromFile(Path.of(args[0]));
        if (!path.root().id().equals("start")) throw new AssertionError("Wrong root");
    }
}
"""
            )
            subprocess.run([*gradle, "run", f'--args="{fixture}"'], cwd=project, check=True)
        else:
            source = project / "src/main/cpp/main.cpp"
            source.parent.mkdir(parents=True)
            source.write_text(
                """#include "pathplanner/lib/path/PathPlannerPath.h"

int main(int argc, char** argv) {
    if (argc != 2) return 2;
    return pathplanner::PathPlannerPath::fromFile(argv[1]).root().id == "start" ? 0 : 1;
}
"""
            )
            task = f"installWpilibUserProgram{args.platform.capitalize()}ReleaseExecutable"
            subprocess.run([*gradle, task, "-Ptoolchain-optional-systemCore"], cwd=project, check=True)
            executable = project / "build/install/wpilibUserProgram" / args.platform / "release/wpilibUserProgram"
            subprocess.run([str(executable), str(fixture)], cwd=project, check=True)
