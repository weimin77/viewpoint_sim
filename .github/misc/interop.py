#!/usr/bin/env python3
"""Generate external-language interoperability artifacts from [tool.pyseed.interop].

The headless wheel never contains these artifacts.  When no targets are configured
the script is a clean no-op and requires no SWIG installation; when targets are
present it requires SWIG (and for csharp, dotnet when --smoke is requested) and
fails loudly if a required toolchain is missing.
"""

from __future__ import annotations

import argparse
import shutil
import subprocess
import sys
import sysconfig
import zipfile
from pathlib import Path

MISC = Path(__file__).resolve().parent
ROOT = MISC.parents[1]
if str(MISC) not in sys.path:
    sys.path.insert(0, str(MISC))

import meta  # noqa: E402

SWIG_FLAGS = {
    "csharp": "-csharp",
    "java": "-java",
    "lua": "-lua",
    "ruby": "-ruby",
    "go": "-go",
}


def _run(cmd: list[str], cwd: Path = ROOT) -> subprocess.CompletedProcess[str]:
    return subprocess.run(cmd, cwd=str(cwd), capture_output=True, text=True, check=False)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--smoke", action="store_true", help="also compile generated C# bindings when dotnet exists")
    parser.add_argument("--root", default=str(ROOT))
    args = parser.parse_args(argv)
    root = Path(args.root)
    try:
        config = meta.load_config(root)
    except meta.ConfigError as exc:
        print(f"[interop] error: {exc}", file=sys.stderr)
        return 2
    targets = config["interop"]["targets"]
    if not targets:
        print("[interop] OK (interop.targets is empty; SWIG not required)")
        return 0
    swig = shutil.which("swig")
    if swig is None:
        print("[interop] FAIL: interop targets configured but SWIG is not installed", file=sys.stderr)
        return 2
    c_sources: list[str] = []
    include_dirs: set[str] = {str(root / "src"), str(root / "src" / config["import_name"])}
    for ext in config["foreign"]["extensions"]:
        if ext["language"] in {"c", "cpp"}:
            for source in ext["sources"]:
                c_sources.append(str(root / source))
                include_dirs.add(str((root / source).parent))
            for header in ext.get("headers", []):
                include_dirs.add(str((root / header).parent))
    if not c_sources:
        print("[interop] FAIL: interop requires at least one declared C/C++ foreign source", file=sys.stderr)
        return 2
    py_include = sysconfig.get_path("include")
    if py_include:
        include_dirs.add(str(py_include))
    for target in targets:
        language = str(target["language"])
        module = str(target["module"])
        interface = root / str(target["interface"])
        output_name = str(target.get("output") or module)
        outdir = root / "build" / "interop" / output_name
        shutil.rmtree(outdir, ignore_errors=True)
        outdir.mkdir(parents=True)
        wrapper = outdir / f"{module}_wrap.c"
        cmd = [swig, SWIG_FLAGS[language], "-I" + str(root / "src")]
        if language == "csharp" and target.get("namespace"):
            cmd += ["-namespace", str(target["namespace"])]
        cmd += ["-outdir", str(outdir), "-o", str(wrapper), str(interface)]
        done = _run(cmd)
        if done.returncode != 0:
            print(f"[interop] SWIG failed for {language}: {done.stdout}\n{done.stderr}", file=sys.stderr)
            return 1
        compiler = (
            shutil.which("g++") if any(source.endswith((".cpp", ".cc", ".cxx")) for source in c_sources) else None
        )
        compiler = compiler or shutil.which("gcc") or shutil.which("cc")
        if compiler is None:
            print("[interop] FAIL: a C/C++ compiler is required", file=sys.stderr)
            return 2
        if sys.platform == "darwin":
            lib_name = f"lib{module}.dylib"
            link_flags = ["-dynamiclib"]
        elif sys.platform.startswith("win"):
            lib_name = f"{module}.dll"
            link_flags = ["-shared"]
        else:
            lib_name = f"lib{module}.so"
            link_flags = ["-shared"]
        lib_path = outdir / lib_name
        compile_cmd = [
            compiler,
            *link_flags,
            "-fPIC",
            "-O2",
            *[f"-I{directory}" for directory in sorted(include_dirs)],
            *c_sources,
            str(wrapper),
            "-o",
            str(lib_path),
        ]
        built = _run(compile_cmd)
        if built.returncode != 0:
            print(f"[interop] shared library build failed: {built.stdout}\n{built.stderr}", file=sys.stderr)
            return 1
        if language == "csharp" and args.smoke:
            dotnet = shutil.which("dotnet")
            if dotnet is None:
                print("[interop] FAIL: --smoke requires dotnet for csharp targets", file=sys.stderr)
                return 2
            project_dir = outdir / "csharp-smoke"
            project_dir.mkdir(exist_ok=True)
            for cs_file in outdir.glob("*.cs"):
                shutil.copy2(cs_file, project_dir / cs_file.name)
            (project_dir / "InteropSmoke.csproj").write_text(
                '<Project Sdk="Microsoft.NET.Sdk">\n'
                "  <PropertyGroup><TargetFramework>net8.0</TargetFramework>"
                "<Nullable>enable</Nullable><ImplicitUsings>enable</ImplicitUsings></PropertyGroup>\n"
                "</Project>\n",
                encoding="utf-8",
            )
            dotnet_build = _run([dotnet, "build", "--nologo", "-c", "Release"], cwd=project_dir)
            if dotnet_build.returncode != 0:
                print(
                    f"[interop] dotnet build failed: {dotnet_build.stdout}\n{dotnet_build.stderr}",
                    file=sys.stderr,
                )
                return 1
        archive_dir = root / "dist"
        archive_dir.mkdir(exist_ok=True)
        archive = archive_dir / f"{output_name}-{config['project']['version']}-interop-{language}.zip"
        with zipfile.ZipFile(archive, "w", compression=zipfile.ZIP_DEFLATED) as bundle:
            for path in sorted(outdir.rglob("*")):
                if path.is_file():
                    bundle.write(path, path.relative_to(outdir).as_posix())
        print(f"[interop] OK: {language} -> {archive.relative_to(root).as_posix()} ({lib_name})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
