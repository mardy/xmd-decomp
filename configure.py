#!/usr/bin/env python3

###
# Generates build files for the project.
# This file also includes the project configuration,
# such as compiler flags and the object matching status.
#
# Usage:
#   python3 configure.py
#   ninja
#
# Append --help to see available options.
###

import argparse
import sys
from pathlib import Path
from typing import Any, Dict, List

from tools.project import (
    Object,
    ProgressCategory,
    ProjectConfig,
    calculate_progress,
    generate_build,
    is_windows,
)

# Game versions
DEFAULT_VERSION = 0
VERSIONS = [
    "SX8E52",  # 0
]

parser = argparse.ArgumentParser()
parser.add_argument(
    "mode",
    choices=["configure", "progress"],
    default="configure",
    help="script mode (default: configure)",
    nargs="?",
)
parser.add_argument(
    "-v",
    "--version",
    choices=VERSIONS,
    type=str.upper,
    default=VERSIONS[DEFAULT_VERSION],
    help="version to build",
)
parser.add_argument(
    "--build-dir",
    metavar="DIR",
    type=Path,
    default=Path("build"),
    help="base build directory (default: build)",
)
parser.add_argument(
    "--binutils",
    metavar="BINARY",
    type=Path,
    help="path to binutils (optional)",
)
parser.add_argument(
    "--compilers",
    metavar="DIR",
    type=Path,
    help="path to compilers (optional)",
)
parser.add_argument(
    "--map",
    action="store_true",
    help="generate map file(s)",
)
parser.add_argument(
    "--debug",
    action="store_true",
    help="build with debug info (non-matching)",
)
if not is_windows():
    parser.add_argument(
        "--wrapper",
        metavar="BINARY",
        type=Path,
        help="path to wibo or wine (optional)",
    )
parser.add_argument(
    "--dtk",
    metavar="BINARY | DIR",
    type=Path,
    help="path to decomp-toolkit binary or source (optional)",
)
parser.add_argument(
    "--objdiff",
    metavar="BINARY | DIR",
    type=Path,
    help="path to objdiff-cli binary or source (optional)",
)
parser.add_argument(
    "--sjiswrap",
    metavar="EXE",
    type=Path,
    help="path to sjiswrap.exe (optional)",
)
parser.add_argument(
    "--ninja",
    metavar="BINARY",
    type=Path,
    help="path to ninja binary (optional)",
)
parser.add_argument(
    "--verbose",
    action="store_true",
    help="print verbose output",
)
parser.add_argument(
    "--non-matching",
    dest="non_matching",
    action="store_true",
    help="builds equivalent (but non-matching) or modded objects",
)
parser.add_argument(
    "--warn",
    dest="warn",
    type=str,
    choices=["all", "off", "error"],
    help="how to handle warnings",
)
parser.add_argument(
    "--no-progress",
    dest="progress",
    action="store_false",
    help="disable progress calculation",
)
args = parser.parse_args()

config = ProjectConfig()
config.version = str(args.version)
version_num = VERSIONS.index(config.version)

# Apply arguments
config.build_dir = args.build_dir
config.dtk_path = args.dtk
config.objdiff_path = args.objdiff
config.binutils_path = args.binutils
config.compilers_path = args.compilers
config.generate_map = args.map
config.non_matching = args.non_matching
config.sjiswrap_path = args.sjiswrap
config.ninja_path = args.ninja
config.progress = args.progress
if not is_windows():
    config.wrapper = args.wrapper
# Don't build asm unless we're --non-matching
if not config.non_matching:
    config.asm_dir = None

# Tool versions
config.binutils_tag = "2.42-2"
config.compilers_tag = "20251118"
config.dtk_tag = "v1.8.3"
config.objdiff_tag = "v3.6.1"
config.sjiswrap_tag = "v1.2.2"
config.wibo_tag = "1.0.3"

# Project
config.config_path = Path("config") / config.version / "config.yml"
config.check_sha_path = Path("config") / config.version / "build.sha1"
config.asflags = [
    "-mgekko",
    "--strip-local-absolute",
    "-I include",
    f"-I build/{config.version}/include",
    f"--defsym BUILD_VERSION={version_num}",
]
config.ldflags = [
    "-fp hardware",
    "-nodefaults",
]
if args.debug:
    config.ldflags.append("-gdwarf-2")
if args.map:
    config.ldflags.append("-mapunused")
    config.ldflags.append("-listclosure") # For Wii linkers

# Use for any additional files that should cause a re-configure when modified
config.reconfig_deps = []

# Optional numeric ID for decomp.me preset
# Can be overridden in libraries or objects
config.scratch_preset_id = None

# Base flags, common to most GC/Wii games.
# Generally leave untouched, with overrides added below.
cflags_base = [
    "-nodefaults",
    "-proc gekko",
    "-align powerpc",
    "-enum int",
    "-fp hardware",
    "-Cpp_exceptions off",
    "-O4,p",
    #"-inline auto",
    '-pragma "cats off"',
    '-pragma "warn_notinlined off"',
    "-maxerrors 1",
    "-nosyspath",
    "-RTTI off",
    "-str reuse",
    "-i src/sdk/RVL_SDK",
    '-i src/sdk/PowerPC_EABI_Support/MSL/MSL_C',
    f"-i build/{config.version}/include",
    f"-DBUILD_VERSION={version_num}",
    f"-DVERSION_{config.version}",
    '-DDECOMP_MATCH=1',
]

# Debug flags
if args.debug:
    cflags_base.extend(["-sym dwarf-2,full", "-DDEBUG=1"])
else:
    cflags_base.append("-DNDEBUG=1")

# Warning flags
if args.warn == "all":
    cflags_base.append("-W all")
elif args.warn == "off":
    cflags_base.append("-W off")
elif args.warn == "error":
    cflags_base.append("-W error")

# Metrowerks library flags
cflags_runtime = [
    *cflags_base,
    "-use_lmw_stmw on",
    "-gccinc",
    #"-inline auto",
]

# REL flags
cflags_rel = [
    *cflags_base,
    "-sdata 0",
    "-sdata2 0",
]

config.linker_version = "Wii/1.0"

config.shift_jis = False
config.progress_all = False

# Helper function for Dolphin libraries
def DolphinLib(lib_name: str, objects: List[Object]) -> Dict[str, Any]:
    return {
        "lib": lib_name,
        "mw_version": "GC/1.2.5n",
        "cflags": cflags_base,
        "progress_category": "sdk",
        "objects": objects,
    }


# Helper function for REL script objects
def Rel(lib_name: str, objects: List[Object]) -> Dict[str, Any]:
    return {
        "lib": lib_name,
        "mw_version": "GC/1.3.2",
        "cflags": cflags_rel,
        "progress_category": "game",
        "objects": objects,
    }


# Helper function for RVL_SDK libraries
def RVLSDKLib(lib_name: str, objects: List[Object]) -> Dict[str, Any]:
    return {
        "lib": lib_name,
        "mw_version": config.linker_version,
        "cflags": [
            *cflags_sdk,
            f"-i src/sdk/RVL_SDK/private/{lib_name}",
        ],
        "progress_category": "sdk",
        "objects": objects,
    }


Matching = True                   # Object matches and should be linked
NonMatching = False               # Object does not match and should not be linked
Equivalent = config.non_matching  # Object should be linked when configured with --non-matching


# Object is only matching for specific versions
def MatchingFor(*versions):
    return config.version in versions


cflags_sdk = [
    *cflags_runtime,
    "-lang=c99",
    "-func_align 16",
    "-use_lmw_stmw off",
    "-ipa file",
    "-i src/sdk/RVL_SDK/revolution",
    "-i src/sdk/PowerPC_EABI_Support/MSL",
    "-i src/sdk/RVL_SDK",
    "-i src/sdk/",
]
cflags_sdk_bte = [
    *cflags_sdk,
    "-i src/sdk/RVL_SDK/private/bte",
]
cflags_sdk_bte_noalign = [
    *cflags_sdk_bte,
    "-inline all",
    "-func_align 4",
]
config.warn_missing_config = True
config.warn_missing_source = False
config.libs = [
    {
        "lib": "Runtime.PPCEABI.H",
        "mw_version": config.linker_version,
        "cflags": cflags_runtime,
        "progress_category": "sdk",  # str | List[str]
        "objects": [
            Object(NonMatching, "Runtime.PPCEABI.H/global_destructor_chain.c"),
            Object(NonMatching, "Runtime.PPCEABI.H/__init_cpp_exceptions.cpp"),
        ],
    },
    {
        "lib": "mergedfuns",
        "mw_version": config.linker_version,
        "cflags": cflags_runtime,
        "progress_category": "sdk",  # str | List[str]
        "objects": [
            Object(Matching, "merged_fn_801F1250.c"),
        ],
    },
    RVLSDKLib("kpad", [
            Object(Matching, "sdk/RVL_SDK/src/kpad/KPAD.c"),
            Object(Equivalent, "sdk/RVL_SDK/src/kpad/KMPLS.c"),
            Object(Equivalent, "sdk/RVL_SDK/src/kpad/KZMplsTestSub.c"),
        ],
    ),
    RVLSDKLib("wpad", [
            Object(Matching, "sdk/RVL_SDK/src/wpad/WPAD.c"),
            Object(Matching, "sdk/RVL_SDK/src/wpad/WPADEncrypt.c"),
            Object(Equivalent, "sdk/RVL_SDK/src/wpad/WPADHIDParser.c"),
            Object(Matching, "sdk/RVL_SDK/src/wpad/WPADMem.c"),
            Object(Matching, "sdk/RVL_SDK/src/wpad/WUD.c"),
            Object(Matching, "sdk/RVL_SDK/src/wpad/WUDHidHost.c"),
        ],
    ),
    {
        "lib": "bte",
        "mw_version": config.linker_version,
        "cflags": cflags_sdk_bte,
        "progress_category": "sdk",
        "objects": [
            Object(Equivalent, "sdk/RVL_SDK/src/bte/gki_buffer.c"),
            Object(Matching, "sdk/RVL_SDK/src/bte/gki_time.c"),
            Object(Matching, "sdk/RVL_SDK/src/bte/gki_ppc.c"),

            Object(Matching, "sdk/RVL_SDK/src/bte/hcisu_h2.c"),
            Object(Matching, "sdk/RVL_SDK/src/bte/uusb_ppc.c"),
            Object(Matching, "sdk/RVL_SDK/src/bte/bta_dm_cfg.c"),
            Object(Matching, "sdk/RVL_SDK/src/bte/bta_hh_cfg.c"),
            Object(Matching, "sdk/RVL_SDK/src/bte/bta_sys_cfg.c"),
            Object(Matching, "sdk/RVL_SDK/src/bte/bte_hcisu.c"),
            Object(Matching, "sdk/RVL_SDK/src/bte/bte_init.c"),
            Object(Matching, "sdk/RVL_SDK/src/bte/bte_logmsg.c"),
            Object(Matching, "sdk/RVL_SDK/src/bte/bte_main.c"),
            Object(Matching, "sdk/RVL_SDK/src/bte/btu_task1.c"),
            Object(Matching, "sdk/RVL_SDK/src/bte/bd.c", cflags=cflags_sdk_bte_noalign),
            Object(Matching, "sdk/RVL_SDK/src/bte/bta_sys_conn.c", cflags=cflags_sdk_bte_noalign),
            Object(Matching, "sdk/RVL_SDK/src/bte/bta_sys_main.c", cflags=cflags_sdk_bte_noalign),
            Object(Matching, "sdk/RVL_SDK/src/bte/ptim.c", cflags=cflags_sdk_bte_noalign),
            Object(Matching, "sdk/RVL_SDK/src/bte/utl.c", cflags=cflags_sdk_bte_noalign),

            Object(Matching, "sdk/RVL_SDK/src/bte/bta_dm_act.c", mw_version = "GC/3.0a5", cflags=cflags_sdk_bte_noalign),
            Object(Matching, "sdk/RVL_SDK/src/bte/bta_dm_api.c", mw_version = "GC/3.0a5", cflags=cflags_sdk_bte_noalign),
            Object(Matching, "sdk/RVL_SDK/src/bte/bta_dm_main.c", cflags=cflags_sdk_bte_noalign),
            Object(Matching, "sdk/RVL_SDK/src/bte/bta_dm_pm.c", cflags=cflags_sdk_bte_noalign, mw_version = "GC/3.0a5"),

            Object(Matching, "sdk/RVL_SDK/src/bte/bta_hh_act.c", cflags=cflags_sdk_bte_noalign, mw_version = "GC/3.0a5"),
            Object(Matching, "sdk/RVL_SDK/src/bte/bta_hh_api.c", cflags=cflags_sdk_bte_noalign, mw_version = "GC/3.0a5"),
            Object(Matching, "sdk/RVL_SDK/src/bte/bta_hh_main.c", cflags=cflags_sdk_bte_noalign, mw_version = "GC/3.0a5"),
            Object(Matching, "sdk/RVL_SDK/src/bte/bta_hh_utils.c", cflags=cflags_sdk_bte_noalign, mw_version = "GC/3.0a5"),

            Object(Equivalent, "sdk/RVL_SDK/src/bte/btm_acl.c", cflags=cflags_sdk_bte_noalign, mw_version = "GC/3.0a5"),
            Object(Matching, "sdk/RVL_SDK/src/bte/btm_dev.c", cflags=cflags_sdk_bte_noalign, mw_version = "GC/3.0a5"),
            Object(Equivalent, "sdk/RVL_SDK/src/bte/btm_devctl.c", cflags=cflags_sdk_bte_noalign, mw_version = "GC/3.0a5"),
            Object(Matching, "sdk/RVL_SDK/src/bte/btm_discovery.c", cflags=cflags_sdk_bte_noalign, mw_version = "GC/3.0a5"),
            Object(Equivalent, "sdk/RVL_SDK/src/bte/btm_inq.c", cflags=cflags_sdk_bte_noalign, mw_version = "GC/3.0a5"),
            Object(Equivalent, "sdk/RVL_SDK/src/bte/btm_main.c", mw_version = "GC/3.0a5"),
            Object(Equivalent, "sdk/RVL_SDK/src/bte/btm_pm.c", cflags=cflags_sdk_bte_noalign, mw_version = "GC/3.0a5"),
            Object(Equivalent, "sdk/RVL_SDK/src/bte/btm_sco.c", cflags=cflags_sdk_bte_noalign, mw_version = "GC/3.0a5"),
            Object(Equivalent, "sdk/RVL_SDK/src/bte/btm_sec.c", cflags=cflags_sdk_bte_noalign, mw_version = "GC/3.0a5"),

            Object(Equivalent, "sdk/RVL_SDK/src/bte/btu_hcif.c", cflags=cflags_sdk_bte_noalign, mw_version = "GC/3.0a5"),
            Object(Matching, "sdk/RVL_SDK/src/bte/btu_init.c", cflags=cflags_sdk_bte_noalign, mw_version = "GC/3.0a5"),

            Object(Matching, "sdk/RVL_SDK/src/bte/wbt_ext.c", cflags=cflags_sdk_bte_noalign, mw_version = "GC/3.0a5"),

            Object(Matching, "sdk/RVL_SDK/src/bte/gap_api.c", cflags=cflags_sdk_bte_noalign, mw_version = "GC/3.0a5"),
            Object(Equivalent, "sdk/RVL_SDK/src/bte/gap_conn.c", cflags=cflags_sdk_bte_noalign, mw_version = "GC/3.0a5"),
            Object(Equivalent, "sdk/RVL_SDK/src/bte/gap_utils.c", cflags=cflags_sdk_bte_noalign, mw_version = "GC/3.0a5"),

            Object(Matching, "sdk/RVL_SDK/src/bte/hcicmds.c", cflags=cflags_sdk_bte_noalign, mw_version = "GC/3.0a5"),

            Object(Matching, "sdk/RVL_SDK/src/bte/hidd_api.c", cflags=cflags_sdk_bte_noalign, mw_version = "GC/3.0a5"),
            Object(Matching, "sdk/RVL_SDK/src/bte/hidd_conn.c", cflags=cflags_sdk_bte_noalign, mw_version = "GC/3.0a5"),
            Object(Matching, "sdk/RVL_SDK/src/bte/hidd_mgmt.c", cflags=cflags_sdk_bte_noalign, mw_version = "GC/3.0a5"),
            Object(Matching, "sdk/RVL_SDK/src/bte/hidd_pm.c", cflags=cflags_sdk_bte_noalign, mw_version = "GC/3.0a5"),
            Object(Matching, "sdk/RVL_SDK/src/bte/hidh_api.c", cflags=cflags_sdk_bte_noalign, mw_version = "GC/3.0a5"),
            Object(Equivalent, "sdk/RVL_SDK/src/bte/hidh_conn.c", cflags=cflags_sdk_bte_noalign, mw_version = "GC/3.0a5"),

            Object(Equivalent, "sdk/RVL_SDK/src/bte/l2c_api.c", cflags=cflags_sdk_bte_noalign, mw_version = "GC/3.0a5"),
            Object(Equivalent, "sdk/RVL_SDK/src/bte/l2c_csm.c", cflags=cflags_sdk_bte_noalign, mw_version = "GC/3.0a5"),
            Object(Equivalent, "sdk/RVL_SDK/src/bte/l2c_link.c", cflags=cflags_sdk_bte_noalign, mw_version = "GC/3.0a5"),
            Object(Equivalent, "sdk/RVL_SDK/src/bte/l2c_main.c", cflags=cflags_sdk_bte_noalign, mw_version = "GC/3.0a5"),
            Object(Equivalent, "sdk/RVL_SDK/src/bte/l2c_utils.c", cflags=cflags_sdk_bte_noalign, mw_version = "GC/3.0a5"),

            Object(Matching, "sdk/RVL_SDK/src/bte/port_api.c", cflags=cflags_sdk_bte_noalign, mw_version = "GC/3.0a5"),
            Object(Equivalent, "sdk/RVL_SDK/src/bte/port_rfc.c", cflags=cflags_sdk_bte_noalign, mw_version = "GC/3.0a5"),
            Object(Matching, "sdk/RVL_SDK/src/bte/port_utils.c", cflags=cflags_sdk_bte_noalign, mw_version = "GC/3.0a5"),

            Object(Equivalent, "sdk/RVL_SDK/src/bte/rfc_l2cap_if.c", cflags=cflags_sdk_bte_noalign, mw_version = "GC/3.0a5"),
            Object(Equivalent, "sdk/RVL_SDK/src/bte/rfc_mx_fsm.c", cflags=cflags_sdk_bte_noalign, mw_version = "GC/3.0a5"),
            Object(Equivalent, "sdk/RVL_SDK/src/bte/rfc_port_fsm.c", cflags=cflags_sdk_bte_noalign, mw_version = "GC/3.0a5"),
            Object(Matching, "sdk/RVL_SDK/src/bte/rfc_port_if.c", cflags=cflags_sdk_bte_noalign, mw_version = "GC/3.0a5"),
            Object(Matching, "sdk/RVL_SDK/src/bte/rfc_ts_frames.c", cflags=cflags_sdk_bte_noalign, mw_version = "GC/3.0a5"),
            Object(Equivalent, "sdk/RVL_SDK/src/bte/rfc_utils.c", cflags=cflags_sdk_bte_noalign, mw_version = "GC/3.0a5"),

            Object(Matching, "sdk/RVL_SDK/src/bte/sdp_api.c", cflags=cflags_sdk_bte_noalign, mw_version = "GC/3.0a5"),
            Object(Equivalent, "sdk/RVL_SDK/src/bte/sdp_db.c", cflags=cflags_sdk_bte_noalign, mw_version = "GC/3.0a5"),
            Object(Equivalent, "sdk/RVL_SDK/src/bte/sdp_discovery.c", cflags=cflags_sdk_bte_noalign, mw_version = "GC/3.0a5"),
            Object(Equivalent, "sdk/RVL_SDK/src/bte/sdp_main.c", cflags=cflags_sdk_bte_noalign, mw_version = "GC/3.0a5"),
            Object(Equivalent, "sdk/RVL_SDK/src/bte/sdp_server.c", cflags=cflags_sdk_bte_noalign, mw_version = "GC/3.0a5"),
            Object(Equivalent, "sdk/RVL_SDK/src/bte/sdp_utils.c", cflags=cflags_sdk_bte_noalign, mw_version = "GC/3.0a5"),
        ]
    },
]


# Optional callback to adjust link order. This can be used to add, remove, or reorder objects.
# This is called once per module, with the module ID and the current link order.
#
# For example, this adds "dummy.c" to the end of the DOL link order if configured with --non-matching.
# "dummy.c" *must* be configured as a Matching (or Equivalent) object in order to be linked.
def link_order_callback(module_id: int, objects: List[str]) -> List[str]:
    # Don't modify the link order for matching builds
    if not config.non_matching:
        return objects
    if module_id == 0:  # DOL
        return objects + ["dummy.c"]
    return objects


# Uncomment to enable the link order callback.
# config.link_order_callback = link_order_callback


# Optional extra categories for progress tracking
# Adjust as desired for your project
config.progress_categories = [
    ProgressCategory("game", "Game Code"),
    ProgressCategory("sdk", "SDK Code"),
]
config.progress_each_module = args.verbose
# Optional extra arguments to `objdiff-cli report generate`
config.progress_report_args = [
    # Marks relocations as mismatching if the target value is different
    # Default is "functionRelocDiffs=none", which is most lenient
    # "--config functionRelocDiffs=data_value",
]

if args.mode == "configure":
    # Write build.ninja and objdiff.json
    generate_build(config)
elif args.mode == "progress":
    # Print progress information
    calculate_progress(config)
else:
    sys.exit("Unknown mode: " + args.mode)
