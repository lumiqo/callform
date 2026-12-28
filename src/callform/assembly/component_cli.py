"""Commands for composite descriptors."""

import json
import sys

from . import Component, ExportError


def add_parser(sub):
    commands = sub.add_parser("component").add_subparsers(dest="action")
    for action in ("validate", "tree", "inspect", "export"):
        p = commands.add_parser(action)
        p.add_argument("path")
        p.add_argument("--root")
        if action == "export":
            p.add_argument("-o", "--output", required=True)
        if action == "inspect":
            p.add_argument("--ports", action="store_true")
            p.add_argument("--joints", action="store_true")
        p.set_defaults(fn=run)


def run(args):
    try:
        c = Component.load(args.path, root=args.root)
        if args.action == "validate":
            print("OK")
        elif args.action == "export":
            c.export(args.output)
        else:
            graph = c.pose().evaluate()
            if args.action == "tree":
                print(c.id)
                for name, child in graph.nodes.items():
                    if name:
                        print(
                            "  " * (1 + name.count("/"))
                            + name.split("/")[-1]
                            + " ["
                            + child.id
                            + "]"
                        )
            else:
                result = {}
                if not args.ports or args.joints:
                    result["joints"] = {k: j["type"] for k, j in graph.joints.items()}
                if not args.joints or args.ports:
                    result["ports"] = {
                        p: {
                            k: graph.port(p, k).to_dict()
                            for k in [*n.ports, *n.sources]
                        }
                        for p, n in graph.nodes.items()
                    }
                print(json.dumps(result, indent=2))
        return 0
    except (ValueError, OSError, ExportError) as exc:
        print(exc, file=sys.stderr)
        return 1
