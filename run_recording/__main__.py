"""Produce or independently verify an auditable recorded-analysis run."""

import argparse
from datetime import datetime
import json
from pathlib import Path
import uuid

from .core import create, verify


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='command',required=True)
    produce = sub.add_parser('create',help='Copy original, generate overlay and CSV, then verify all artifacts.')
    produce.add_argument('source',type=Path)
    produce.add_argument('--output',type=Path)
    produce.add_argument('--config',type=Path)
    check = sub.add_parser('verify',help='Re-open and independently validate an existing run.')
    check.add_argument('run',type=Path)
    args = parser.parse_args()
    try:
        if args.command == 'create':
            output = args.output or Path('runs')/('recorded-'+datetime.now().strftime('%Y%m%d-%H%M%S')+'-'+uuid.uuid4().hex[:8])
            result = create(args.source,output,args.config)
        else:
            output = args.run
            result = verify(output)
        print(json.dumps(result,indent=2),flush=True)
        print(f'VERIFIED recorded_analysis: {output.resolve()}',flush=True)
    except Exception as exc:
        parser.exit(1,f'Run {args.command} failed: {exc}\nThis attempt is not a verified result.\n')


if __name__ == '__main__':
    main()
