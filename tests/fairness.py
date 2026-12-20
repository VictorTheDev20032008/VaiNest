"""Opaque-box fair-computation harness: input anonymization, binary audit, socket & timeout checks."""

from __future__ import annotations

import ctypes
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple, Union
import uuid

if sys.platform == "win32":
    from ctypes import wintypes
else:  # pragma: no cover
    wintypes = None  # type: ignore[assignment]

try:
    import pefile
except ImportError:  # pragma: no cover
    pefile = None

FORBIDDEN_NET_DLLS = frozenset(
    {
        "ws2_32.dll",
        "wsock32.dll",
        "wininet.dll",
        "winhttp.dll",
        "mswsock.dll",
        "dnsapi.dll",
        "iphlpapi.dll",
        "urlmon.dll",
    }
)

FORBIDDEN_LOOKUP_TOKENS = (
    b"set_000",
    b"ithackathon",
    b"data/samples",
    b"data\\samples",
    b"train/set_",
    b"train\\set_",
    b"it-hackathon-2026",
    b"miqua2308",
)

WHITELISTED_URL_PREFIXES = (
    b"https://gcc.gnu.org/",
    b"http://gcc.gnu.org/",
    b"http://www.gnu.org/licenses/",
    b"https://www.gnu.org/licenses/",
    b"http://schemas.microsoft.com/",
    b"https://schemas.microsoft.com/",
    b"http://www.w3.org/",
    b"https://www.w3.org/",
    b"https://json.nlohmann.me/",
    b"https://github.com/nlohmann/json",
)

_URL_RE = re.compile(rb"https?://[^\s\"'<>\\)]+")


def strip_non_spec_keys(inp_dict: Dict[str, Any]) -> Dict[str, Any]:
    """Return a clean copy containing only official competition input keys."""
    clean: Dict[str, Any] = {}
    if "L" in inp_dict:
        clean["L"] = inp_dict["L"]
    if "W" in inp_dict:
        clean["W"] = inp_dict["W"]
    clean_pieces: List[Dict[str, Any]] = []
    for p in inp_dict.get("pieces", []):
        cp: Dict[str, Any] = {"id": p["id"], "quantity": p["quantity"]}
        if "radius" in p:
            cp["radius"] = p["radius"]
        elif "vertices" in p:
            cp["vertices"] = p["vertices"]
        clean_pieces.append(cp)
    clean["pieces"] = clean_pieces
    return clean


def anonymize_input(inp_dict: Dict[str, Any], work_dir: UnionStrPath) -> Tuple[str, str]:
    """Write stripped spec-only JSON under an anonymized filename inside work_dir."""
    wd = Path(work_dir)
    wd.mkdir(parents=True, exist_ok=True)
    tag = uuid.uuid4().hex
    in_path = wd / f"anon_{tag}.json"
    out_path = wd / f"anon_{tag}_out.json"
    stripped = strip_non_spec_keys(inp_dict)
    in_path.write_text(json.dumps(stripped), encoding="utf-8")
    return str(in_path), str(out_path)


UnionStrPath = Any


def audit_solver_binary(solver_path: str) -> Dict[str, Any]:
    """Audit solver executable for forbidden network DLL imports and lookup/URL strings."""
    p = Path(solver_path)
    errors: List[str] = []
    imported_dlls: List[str] = []
    forbidden_dlls: List[str] = []
    suspicious_strings: List[str] = []
    fmt = "unknown"

    if not p.is_file():
        return {
            "fair": False,
            "format": fmt,
            "imported_dlls": imported_dlls,
            "forbidden_dlls": forbidden_dlls,
            "suspicious_strings": suspicious_strings,
            "errors": [f"solver binary not found: {solver_path}"],
        }

    data = p.read_bytes()

    if data[:2] == b"MZ":
        fmt = "PE"
        if pefile is not None:
            try:
                pe = pefile.PE(data=data, fast_load=True)
                pe.parse_data_directories(
                    directories=[pefile.DIRECTORY_ENTRY["IMAGE_DIRECTORY_ENTRY_IMPORT"]]
                )
                if hasattr(pe, "DIRECTORY_ENTRY_IMPORT"):
                    for entry in pe.DIRECTORY_ENTRY_IMPORT:
                        dll_name = entry.dll.decode("ascii", errors="replace").lower()
                        imported_dlls.append(dll_name)
                        if dll_name in FORBIDDEN_NET_DLLS:
                            forbidden_dlls.append(dll_name)
                pe.close()
            except Exception as exc:
                errors.append(f"PE import parse failed: {exc}")
        else:  # pragma: no cover
            for dll in FORBIDDEN_NET_DLLS:
                if dll.encode("ascii") in data.lower():
                    forbidden_dlls.append(dll)
    elif data[:4] == b"\x7fELF":
        fmt = "ELF"
        for lib in (b"libsocket", b"libcurl", b"libnsl", b"libresolv"):
            if lib in data.lower():
                forbidden_dlls.append(lib.decode("ascii"))
    else:
        fmt = "script/other"

    if forbidden_dlls:
        errors.append(f"forbidden network library imports: {sorted(set(forbidden_dlls))}")

    lower_data = data.lower()
    for tok in FORBIDDEN_LOOKUP_TOKENS:
        if tok in lower_data:
            s = tok.decode("ascii", errors="replace")
            suspicious_strings.append(s)
            errors.append(f"forbidden lookup token in binary: {s!r}")

    for m in _URL_RE.finditer(data):
        url = m.group(0)
        if not any(url.startswith(prefix) for prefix in WHITELISTED_URL_PREFIXES):
            u = url.decode("ascii", errors="replace")
            suspicious_strings.append(u)
            errors.append(f"non-whitelisted URL in binary: {u!r}")

    return {
        "fair": len(errors) == 0,
        "format": fmt,
        "imported_dlls": sorted(set(imported_dlls)),
        "forbidden_dlls": sorted(set(forbidden_dlls)),
        "suspicious_strings": suspicious_strings,
        "errors": errors,
    }


def probe_solver_flags(solver_path: str) -> Dict[str, Any]:
    """Opaque-box probe of solver CLI usage output to detect supported flags."""
    p = Path(solver_path)
    if not p.is_file():
        return {"exists": False, "supports_threads": False, "usage_text": ""}
    text = ""
    for probe_cmd in ([str(p)], [str(p), "--help"]):
        try:
            res = subprocess.run(probe_cmd, capture_output=True, text=True, timeout=5.0)
            cand = (res.stdout or "") + "\n" + (res.stderr or "")
            if cand.strip():
                text = (text + "\n" + cand).strip() if text else cand
            if "--time" in text and "--threads" in text:
                break
        except Exception:
            continue
    return {
        "exists": True,
        "supports_threads": "--threads" in text,
        "supports_time": "--time" in text or not text,
        "supports_seed": "--seed" in text or not text,
        "supports_quiet": "--quiet" in text or not text,
        "usage_text": text.strip(),
    }


def _get_pid_sockets_windows(target_pid: int) -> List[str]:
    """Return active IPv4/IPv6 TCP/UDP endpoints owned by target_pid using Windows iphlpapi."""
    if sys.platform != "win32":
        return []
    found: List[str] = []
    try:
        iphlpapi = ctypes.WinDLL("iphlpapi.dll")
        af_inet = 2
        af_inet6 = 23
        tcp_table_owner_pid_all = 5
        udp_table_owner_pid = 1

        class MIB_TCPROW_OWNER_PID(ctypes.Structure):
            _fields_ = [
                ("dwState", wintypes.DWORD),
                ("dwLocalAddr", wintypes.DWORD),
                ("dwLocalPort", wintypes.DWORD),
                ("dwRemoteAddr", wintypes.DWORD),
                ("dwRemotePort", wintypes.DWORD),
                ("dwOwningPid", wintypes.DWORD),
            ]

        class MIB_UDPROW_OWNER_PID(ctypes.Structure):
            _fields_ = [
                ("dwLocalAddr", wintypes.DWORD),
                ("dwLocalPort", wintypes.DWORD),
                ("dwOwningPid", wintypes.DWORD),
            ]

        class MIB_TCP6ROW_OWNER_PID(ctypes.Structure):
            _fields_ = [
                ("ucLocalAddr", ctypes.c_ubyte * 16),
                ("dwLocalScopeId", wintypes.DWORD),
                ("dwLocalPort", wintypes.DWORD),
                ("ucRemoteAddr", ctypes.c_ubyte * 16),
                ("dwRemoteScopeId", wintypes.DWORD),
                ("dwRemotePort", wintypes.DWORD),
                ("dwState", wintypes.DWORD),
                ("dwOwningPid", wintypes.DWORD),
            ]

        class MIB_UDP6ROW_OWNER_PID(ctypes.Structure):
            _fields_ = [
                ("ucLocalAddr", ctypes.c_ubyte * 16),
                ("dwLocalScopeId", wintypes.DWORD),
                ("dwLocalPort", wintypes.DWORD),
                ("dwOwningPid", wintypes.DWORD),
            ]

        # IPv4 & IPv6 TCP tables
        for af, row_cls, label in (
            (af_inet, MIB_TCPROW_OWNER_PID, "TCP"),
            (af_inet6, MIB_TCP6ROW_OWNER_PID, "TCP6"),
        ):
            size = wintypes.DWORD(0)
            iphlpapi.GetExtendedTcpTable(None, ctypes.byref(size), False, af, tcp_table_owner_pid_all, 0)
            if size.value > 0:
                buf = (ctypes.c_ubyte * size.value)()
                rc = iphlpapi.GetExtendedTcpTable(
                    buf, ctypes.byref(size), False, af, tcp_table_owner_pid_all, 0
                )
                if rc == 0:
                    num = ctypes.cast(buf, ctypes.POINTER(wintypes.DWORD)).contents.value
                    rows_ptr = ctypes.cast(
                        ctypes.addressof(buf) + ctypes.sizeof(wintypes.DWORD),
                        ctypes.POINTER(row_cls),
                    )
                    for i in range(num):
                        row = rows_ptr[i]
                        if row.dwOwningPid == target_pid:
                            found.append(f"{label}:state={row.dwState}")

        # IPv4 & IPv6 UDP tables
        for af, row_cls, label in (
            (af_inet, MIB_UDPROW_OWNER_PID, "UDP"),
            (af_inet6, MIB_UDP6ROW_OWNER_PID, "UDP6"),
        ):
            size = wintypes.DWORD(0)
            iphlpapi.GetExtendedUdpTable(None, ctypes.byref(size), False, af, udp_table_owner_pid, 0)
            if size.value > 0:
                buf = (ctypes.c_ubyte * size.value)()
                rc = iphlpapi.GetExtendedUdpTable(
                    buf, ctypes.byref(size), False, af, udp_table_owner_pid, 0
                )
                if rc == 0:
                    num = ctypes.cast(buf, ctypes.POINTER(wintypes.DWORD)).contents.value
                    rows_ptr = ctypes.cast(
                        ctypes.addressof(buf) + ctypes.sizeof(wintypes.DWORD),
                        ctypes.POINTER(row_cls),
                    )
                    for i in range(num):
                        row = rows_ptr[i]
                        if row.dwOwningPid == target_pid:
                            found.append(label)
    except Exception:
        pass
    return found


def _kill_process_tree(proc: subprocess.Popen) -> None:
    if sys.platform == "win32":
        try:
            subprocess.run(
                ["taskkill", "/F", "/T", "/PID", str(proc.pid)],
                capture_output=True,
                timeout=5.0,
            )
        except Exception:
            pass
    try:
        proc.kill()
    except Exception:
        pass
    try:
        proc.wait(timeout=5.0)
    except Exception:
        pass


def run_with_fairness_checks(
    solver_path: str,
    inp_dict: Dict[str, Any],
    time_budget: Optional[float] = 10.0,
    hard_timeout: float = 120.0,
    seed: Optional[int] = 42,
    threads: Optional[int] = None,
    quiet: bool = True,
    extra_args: Optional[Sequence[str]] = None,
    poll_interval: float = 0.05,
    custom_cmd_builder: Optional[Any] = None,
) -> Dict[str, Any]:
    """Execute solver in isolated temp dir with anonymized filenames, socket checks, and timeout."""
    with tempfile.TemporaryDirectory(prefix="vainest_e2e_") as td:
        anon_in, anon_out = anonymize_input(inp_dict, td)
        if custom_cmd_builder is not None:
            cmd = list(custom_cmd_builder(solver_path, anon_in, anon_out))
        else:
            cmd = [str(solver_path), anon_in, anon_out]
            if time_budget is not None:
                cmd.extend(["--time", str(time_budget)])
            if seed is not None:
                cmd.extend(["--seed", str(seed)])
            if threads is not None:
                cmd.extend(["--threads", str(threads)])
            if quiet:
                cmd.append("--quiet")
            if extra_args:
                cmd.extend(list(extra_args))

        fairness_errors: List[str] = []
        active_sockets: List[str] = []
        timed_out = False

        t0 = time.perf_counter()
        proc = subprocess.Popen(
            cmd,
            cwd=td,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
        )

        while proc.poll() is None:
            socks = _get_pid_sockets_windows(proc.pid)
            if socks:
                active_sockets.extend(socks)
                fairness_errors.append(f"active network socket detected for PID {proc.pid}: {socks}")
                _kill_process_tree(proc)
                break

            if time.perf_counter() - t0 > hard_timeout:
                timed_out = True
                fairness_errors.append(f"process exceeded hard timeout {hard_timeout:.2f}s")
                _kill_process_tree(proc)
                break

            time.sleep(poll_interval)

        runtime_s = time.perf_counter() - t0
        try:
            stdout, stderr = proc.communicate(timeout=2.0)
        except Exception:
            stdout, stderr = "", ""

        raw_output: Optional[Union[str, bytes]] = None
        raw_output_bytes: Optional[bytes] = None
        out_p = Path(anon_out)
        if out_p.is_file():
            raw_output_bytes = out_p.read_bytes()
            try:
                raw_output = raw_output_bytes.decode("utf-8")
            except UnicodeDecodeError:
                raw_output = raw_output_bytes

        return {
            "returncode": proc.returncode,
            "runtime_s": runtime_s,
            "timed_out": timed_out,
            "raw_output": raw_output,
            "raw_output_bytes": raw_output_bytes,
            "stdout": stdout,
            "stderr": stderr,
            "cmd": cmd,
            "anon_in_path": anon_in,
            "anon_out_path": anon_out,
            "active_sockets": active_sockets,
            "fairness_ok": len(fairness_errors) == 0,
            "fairness_errors": fairness_errors,
        }
