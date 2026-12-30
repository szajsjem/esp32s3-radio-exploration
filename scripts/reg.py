"""reg.py LOG REGKEY(e.g. 6204) [feature]: per value of one register, the step-response features (single-register configs)"""
import sys, json, numpy as np
sys.argv_saved = list(sys.argv)
import lfan2  # noqa: runs the analysis (prints); reuse its rows
