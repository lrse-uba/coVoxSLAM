"""Let coVoxSLAM accept the termination "rejection_limit" of its solver (applied in the image only)."""
import sys

OLD = """    case abseil::termination::maximum_iterations: eligible = true; break;
    case abseil::termination::no_free_nodes:
    case abseil::termination::maximum_time:
    case abseil::termination::rejection_limit:
"""
NEW = """    case abseil::termination::maximum_iterations:
    case abseil::termination::rejection_limit: eligible = true; break;
    case abseil::termination::no_free_nodes:
    case abseil::termination::maximum_time:
"""

with open(sys.argv[1], encoding="utf-8") as stream:
    text = stream.read()
if text.count(OLD) != 1:
    sys.exit("solver.cpp differs from commit 4af9898: check the patch")
with open(sys.argv[1], "w", encoding="utf-8") as stream:
    stream.write(text.replace(OLD, NEW))
