#!/usr/bin/env python3
"""Compatibility command for export_fmu.py --implementation compact."""
import sys

from export_fmu import main

if __name__ == '__main__':
    if '--output' not in sys.argv and not any(arg.startswith('--output=') for arg in sys.argv):
        sys.argv.extend(['--output', 'build/compact-fmu'])
    sys.argv.extend(['--implementation', 'compact'])
    main()
