"""Assemble one Maven repository from the platform builds and verify its vendordeps."""

import argparse
import json
from pathlib import Path
import shutil
from zipfile import ZipFile

parser = argparse.ArgumentParser()
parser.add_argument("inputs", type=Path)
parser.add_argument("output", type=Path)
parser.add_argument("version")
args = parser.parse_args()

desktop = "linuxx86-64"
# The Linux host supplies the Java publications, POMs, headers, sources and manifests.
shutil.copytree(args.inputs / desktop, args.output)
names = ["PathPlannerLibCore", "PathPlannerLibCommandsV2", "PathPlannerLibCommandsV3"]
artifacts = args.output / "repo/com/pathplanner/lib"
expected = {f"{name}-java" for name in names} | {f"{name}-cpp" for name in names[:2]}
assert {p.name for p in artifacts.iterdir() if p.is_dir()} == expected, "Unexpected Maven coordinates"
uuids = set()
for name in names:
    manifest = json.loads((args.output / f"{name}.json").read_text())
    assert manifest["version"] == args.version, name
    assert manifest["uuid"] not in uuids, name
    uuids.add(manifest["uuid"])
    java, = manifest["javaDependencies"]
    assert java["artifactId"] == name + "-java" and java["version"] == args.version
    java_dir = Path("repo/com/pathplanner/lib") / java["artifactId"] / args.version
    prefix = f'{java["artifactId"]}-{args.version}'
    for suffix in [".jar", "-sources.jar", "-javadoc.jar", ".pom"]:
        assert (args.output / java_dir / (prefix + suffix)).is_file(), (name, suffix)
    with ZipFile(args.output / java_dir / (prefix + ".jar")) as jar:
        assert any(entry.endswith(".class") for entry in jar.namelist()), name

    if name == "PathPlannerLibCommandsV3":
        assert not manifest["cppDependencies"], name
        assert not (args.output / "repo/com/pathplanner/lib" / (name + "-cpp")).exists()
        continue
    cpp, = manifest["cppDependencies"]
    assert cpp["artifactId"] == name + "-cpp" and cpp["version"] == args.version
    native_dir = Path("repo/com/pathplanner/lib") / cpp["artifactId"] / args.version
    prefix = f'{cpp["artifactId"]}-{args.version}'
    for suffix in ["-headers.zip", "-sources.zip", ".pom"]:
        assert (args.output / native_dir / (prefix + suffix)).is_file(), (name, suffix)
    for platform in cpp["binaryPlatforms"]:
        for linkage in ["", "debug", "static", "staticdebug"]:
            filename = f"{prefix}-{platform}{linkage}.zip"
            src = args.inputs / platform / native_dir / filename
            with ZipFile(src) as archive:
                folder = "static" if linkage.startswith("static") else "shared"
                if platform.startswith("windows"):
                    extensions = [".lib"] if folder == "static" else [".dll", ".lib"]
                elif folder == "static":
                    extensions = [".a"]
                else:
                    extensions = [".dylib" if platform == "osxuniversal" else ".so"]
                members = [
                    p for p in archive.namelist() if f"/{folder}/" in p and cpp["libName"] in Path(p).name
                ]
                for extension in extensions:
                    assert any(p.endswith(extension) for p in members), (src, extension)
            if platform != desktop:
                for artifact in src.parent.glob(filename + "*"):
                    shutil.copy2(artifact, args.output / native_dir)
