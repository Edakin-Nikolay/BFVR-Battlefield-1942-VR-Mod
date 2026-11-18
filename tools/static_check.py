#!/usr/bin/env python3
"""Static analysis for staged C/C++ files: clang-tidy (+ cppcheck when available).

JSON report on stdout, human summary on stderr.
Exit code 1 only when clang-tidy reports at least one error-level finding.
"""
import argparse
import datetime
import json
import os
import re
import shutil
import subprocess
import sys
import time
from pathlib import Path

SOURCE_EXT = {".c", ".cc", ".cpp", ".cxx", ".h", ".hpp"}
DEFAULT_REPO = r"G:\Strata\workspace\BF1942_vr\repo"
DEFAULT_COMPILE_DB = r"G:\Strata\workspace\BF1942_vr\build\bfvr-win32-ninja"
DEFAULT_CLANG_TIDY = r"F:\programming\VisualStudio\VC\Tools\Llvm\x64\bin\clang-tidy.exe"
# The build is 32-bit (MSVC Hostx86\x86); clang-tidy defaults to the x64 host triple
# and then rejects __declspec(naked) with a bogus clang-diagnostic-error.
DEFAULT_EXTRA_ARGS = ["--target=i686-pc-windows-msvc"]
TIDY_TIMEOUT = 180
CPPCHECK_TIMEOUT = 120
LOG_LIMIT = 8000

TIDY_LINE = re.compile(
    r"^(?P<file>.+?):(?P<line>\d+):(?P<col>\d+):\s+"
    r"(?P<sev>fatal error|error|warning|note|remark):\s+"
    r"(?P<msg>.*?)(?:\s+\[(?P<check>[^\]]+)\])?$"
)
CPPCHECK_LINE = re.compile(
    r"^(?P<file>.+?):(?P<line>\d+):(?P<sev>error|warning|style|performance|portability|information):(?P<msg>.*)$"
)


def find_tool(explicit, name, fallbacks):
    if explicit:
        return explicit if Path(explicit).is_file() else None
    found = shutil.which(name)
    if found:
        return found
    for cand in fallbacks:
        if Path(cand).is_file():
            return cand
    return None


def resolve_compile_db(arg, repo):
    if arg:
        p = Path(arg)
        if p.is_file():
            return p.parent
        return p if p.is_dir() else None
    for cand in [repo / "build", repo.parent / "build", repo]:
        if (cand / "compile_commands.json").is_file():
            return cand
    build = repo.parent / "build"
    if build.is_dir():
        for sub in sorted(build.iterdir()):
            if (sub / "compile_commands.json").is_file():
                return sub
    return None


def git_staged(repo):
    try:
        out = subprocess.run(
            ["git", "-C", str(repo), "diff", "--cached", "--name-only", "--diff-filter=ACM"],
            capture_output=True, text=True, timeout=60,
        )
    except (OSError, subprocess.SubprocessError) as exc:
        print("git diff failed: %s" % exc, file=sys.stderr)
        return []
    return [line.strip() for line in out.stdout.splitlines() if line.strip()]


def rel_to_repo(path, repo):
    try:
        return Path(path).resolve().relative_to(repo).as_posix()
    except (ValueError, OSError):
        return Path(path).as_posix()


def collect_files(repo, explicit, max_files):
    raw = explicit if explicit else git_staged(repo)
    picked, skipped = [], []
    for entry in raw:
        p = Path(entry)
        if not p.is_absolute():
            p = repo / entry
        if not p.is_file():
            skipped.append({"file": str(entry), "reason": "missing"})
            continue
        if p.suffix.lower() not in SOURCE_EXT:
            continue
        picked.append(p)
    if max_files and len(picked) > max_files:
        skipped.extend({"file": rel_to_repo(p, repo), "reason": "max-files"} for p in picked[max_files:])
        picked = picked[:max_files]
    # de-duplicate, keep order
    seen, unique = set(), []
    for p in picked:
        key = str(p.resolve()).lower()
        if key not in seen:
            seen.add(key)
            unique.append(p)
    return unique, skipped


def run(cmd, timeout, cwd=None):
    started = time.time()
    try:
        proc = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout,
                              cwd=str(cwd) if cwd else None, errors="replace")
        return {
            "cmd": " ".join(str(c) for c in cmd),
            "exit_code": proc.returncode,
            "output": (proc.stdout or "") + (proc.stderr or ""),
            "timed_out": False,
            "duration_s": round(time.time() - started, 2),
        }
    except subprocess.TimeoutExpired as exc:
        partial = ""
        for chunk in (exc.stdout, exc.stderr):
            if chunk:
                partial += chunk if isinstance(chunk, str) else chunk.decode("utf-8", "replace")
        return {
            "cmd": " ".join(str(c) for c in cmd),
            "exit_code": None,
            "output": partial,
            "timed_out": True,
            "duration_s": round(time.time() - started, 2),
        }
    except OSError as exc:
        return {
            "cmd": " ".join(str(c) for c in cmd),
            "exit_code": None,
            "output": "failed to launch: %s" % exc,
            "timed_out": False,
            "duration_s": round(time.time() - started, 2),
        }


def parse_tidy(output):
    findings = []
    for line in output.splitlines():
        m = TIDY_LINE.match(line.strip())
        if not m:
            continue
        sev = m.group("sev")
        if sev in ("note", "remark"):
            continue
        findings.append({
            "severity": "error" if sev in ("error", "fatal error") else "warning",
            "file": m.group("file"),
            "line": int(m.group("line")),
            "column": int(m.group("col")),
            "message": m.group("msg"),
            "check": m.group("check") or "",
        })
    return findings


def parse_cppcheck(output):
    findings = []
    for line in output.splitlines():
        m = CPPCHECK_LINE.match(line.strip())
        if not m:
            continue
        findings.append({
            "severity": m.group("sev"),
            "file": m.group("file"),
            "line": int(m.group("line")),
            "message": m.group("msg").strip(),
        })
    return findings


def main():
    ap = argparse.ArgumentParser(description="Run clang-tidy/cppcheck over staged C/C++ files.")
    ap.add_argument("--repo", default=DEFAULT_REPO, help="repository root")
    ap.add_argument("--files", nargs="+", default=None, help="explicit files (default: staged files)")
    ap.add_argument("--clang-tidy", default=None, help="path to clang-tidy executable")
    ap.add_argument("--cppcheck", default=None, help="path to cppcheck executable")
    ap.add_argument("--compile-db", default=None, help="directory holding compile_commands.json")
    ap.add_argument("--max-files", type=int, default=20, help="maximum files to analyse (0 = no limit)")
    ap.add_argument("--extra-arg", action="append", default=None,
                    help="extra clang-tidy argument; default keeps the project triple "
                         "--target=i686-pc-windows-msvc (the build is 32-bit, clang otherwise "
                         "parses as x64 and rejects __declspec(naked))")
    args = ap.parse_args()

    repo = Path(args.repo)
    if not repo.is_dir():
        print(json.dumps({"error": "repo not found: %s" % repo}))
        print("static_check: repo not found: %s" % repo, file=sys.stderr)
        return 2

    compile_db = resolve_compile_db(args.compile_db, repo) or Path(DEFAULT_COMPILE_DB)
    tidy = find_tool(args.clang_tidy, "clang-tidy", [DEFAULT_CLANG_TIDY])
    cppcheck = find_tool(args.cppcheck, "cppcheck", [
        r"G:\tools\cppcheck\cppcheck.exe",
        r"C:\Program Files\Cppcheck\cppcheck.exe",
        r"C:\Program Files (x86)\Cppcheck\cppcheck.exe",
    ])
    header_filter = "^" + repo.resolve().as_posix().rstrip("/") + "/src/"

    files, skipped = collect_files(repo, args.files, args.max_files)
    report = {
        "repo": repo.as_posix(),
        "compile_db": compile_db.as_posix(),
        "clang_tidy": tidy,
        "cppcheck": cppcheck,
        "generated_at": datetime.datetime.now().isoformat(timespec="seconds"),
        "files_requested": len(files) + len(skipped),
        "files_checked": [rel_to_repo(p, repo) for p in files],
        "files_skipped": skipped,
        "findings": {},
        "logs": {},
        "runs": {},
        "tool_errors": [],
    }
    if not tidy:
        report["tool_errors"].append("clang-tidy not found")

    started = time.time()
    total_errors = total_warnings = total_cppcheck = 0

    for path in files:
        key = rel_to_repo(path, repo)
        entry = {"clang_tidy": [], "cppcheck": []}
        report["findings"][key] = entry
        report["logs"][key] = {}

        if tidy:
            extra = args.extra_arg if args.extra_arg else DEFAULT_EXTRA_ARGS
            cmd = [tidy, "-p", str(compile_db), "--quiet",
                   "--header-filter=" + header_filter]
            cmd += ["--extra-arg=" + a for a in extra]
            cmd.append(str(path))
            res = run(cmd, TIDY_TIMEOUT)
            output = res.pop("output")
            report["logs"][key]["clang_tidy"] = output[:LOG_LIMIT]
            report["runs"].setdefault(key, {})["clang_tidy"] = {
                k: res[k] for k in ("exit_code", "timed_out", "duration_s")
            }
            if res["timed_out"]:
                report["tool_errors"].append("%s: clang-tidy timed out after %ss" % (key, TIDY_TIMEOUT))
            elif res["exit_code"] not in (0, 1):
                first = next((ln for ln in output.splitlines() if ln.strip()), "")
                report["tool_errors"].append("%s: clang-tidy exit %s: %s" % (key, res["exit_code"], first[:300]))
            entry["clang_tidy"] = parse_tidy(output)
            total_errors += sum(1 for f in entry["clang_tidy"] if f["severity"] == "error")
            total_warnings += sum(1 for f in entry["clang_tidy"] if f["severity"] == "warning")

        if cppcheck:
            res = run([cppcheck, "--enable=warning,performance,portability",
                       "--inline-suppr", "--quiet",
                       "--template={file}:{line}:{severity}:{message}", str(path)], CPPCHECK_TIMEOUT)
            output = res.pop("output")
            report["logs"][key]["cppcheck"] = output[:LOG_LIMIT]
            report["runs"].setdefault(key, {})["cppcheck"] = {
                k: res[k] for k in ("exit_code", "timed_out", "duration_s")
            }
            if res["timed_out"]:
                report["tool_errors"].append("%s: cppcheck timed out after %ss" % (key, CPPCHECK_TIMEOUT))
            entry["cppcheck"] = parse_cppcheck(output)
            total_cppcheck += len(entry["cppcheck"])

        if not entry["clang_tidy"] and not entry["cppcheck"]:
            report["findings"].pop(key)

    report["duration_s"] = round(time.time() - started, 2)
    report["totals"] = {
        "clang_tidy_errors": total_errors,
        "clang_tidy_warnings": total_warnings,
        "cppcheck_findings": total_cppcheck,
        "files_with_findings": len(report["findings"]),
    }

    print(json.dumps(report, indent=2))

    mode = "files" if args.files else "staged"
    print("", file=sys.stderr)
    print("static_check: %d %s file(s) in %.1fs (clang-tidy: %s, cppcheck: %s)" % (
        len(files), mode, report["duration_s"],
        "yes" if tidy else "MISSING", "yes" if cppcheck else "not installed"), file=sys.stderr)
    print("  clang-tidy: %d error(s), %d warning(s)%s" % (
        total_errors, total_warnings,
        " -> BLOCKING" if total_errors else ""), file=sys.stderr)
    if cppcheck:
        print("  cppcheck:   %d finding(s)" % total_cppcheck, file=sys.stderr)
    for key, entry in list(report["findings"].items())[:10]:
        tidy_n = len(entry["clang_tidy"])
        cpp_n = len(entry["cppcheck"])
        print("  %s  tidy=%d cppcheck=%d" % (key, tidy_n, cpp_n), file=sys.stderr)
    if len(report["findings"]) > 10:
        print("  ... %d more file(s)" % (len(report["findings"]) - 10), file=sys.stderr)
    for note in report["tool_errors"][:5]:
        print("  ! %s" % note, file=sys.stderr)
    if not files:
        print("  nothing to check", file=sys.stderr)

    return 1 if total_errors else 0


if __name__ == "__main__":
    sys.exit(main())
