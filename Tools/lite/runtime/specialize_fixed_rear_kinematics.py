"""Omit unused rack derivatives in Lite's existing fixed-rear geometry path."""
import argparse
from pathlib import Path


def transform(source):
    old = 'for(b=0;b<3;b++) {'
    read = 'Rs[k]=r[2][27*b+3*k+1];'
    if source.count(old) != 1 or source.count(read) != 1 or 'if(k==1 && c>=2) continue;' not in source:
        raise ValueError('Unsupported fixed-rear kinematics implementation')
    return source.replace(old, 'for(b=0;b<(c<2?3:2);b++) {').replace(read, 'Rs[k]=c<2?r[2][27*b+3*k+1]:0;')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('header', type=Path)
    args = parser.parse_args()
    args.header.write_text(transform(args.header.read_text()))
