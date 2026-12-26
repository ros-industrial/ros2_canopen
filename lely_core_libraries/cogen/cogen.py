#    Copyright 2022 Christoph Hellmann Santos
#
#    Licensed under the Apache License, Version 2.0 (the "License");
#    you may not use this file except in compliance with the License.
#    You may obtain a copy of the License at
#
#        http://www.apache.org/licenses/LICENSE-2.0
#
#    Unless required by applicable law or agreed to in writing, software
#    distributed under the License is distributed on an "AS IS" BASIS,
#    WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
#    See the License for the specific language governing permissions and
#    limitations under the License.

import sys
import yaml
import argparse


def main():
    parser = argparse.ArgumentParser(
        description="Expands the CANopen bus.yml for further processing."
    )
    parser.add_argument("--input-file", type=str, help="The name of the input file", required=True)
    parser.add_argument(
        "--output-file", type=str, help="The name of the output file", required=True
    )
    args = parser.parse_args()

    with open(args.input_file) as input:
        cfg = yaml.load(input, yaml.FullLoader)

    def fail(reason):
        sys.exit(f"cogen: {args.input_file}: {reason}")

    if not isinstance(cfg, dict):
        fail("must be a mapping with 'master' and 'nodes' entries")
    if "master" not in cfg:
        fail("no 'master' entry")
    master = cfg["master"]
    if not isinstance(master, dict):
        fail("'master' must be a mapping")

    if "nodes" not in cfg:
        fail("no 'nodes' entry; list the slave devices below 'nodes:'")
    nodes = cfg["nodes"]
    if not nodes:
        fail("'nodes' is empty; list the slave devices below 'nodes:'")
    if not isinstance(nodes, dict):
        fail("'nodes' must be a mapping of device names (no '-' before each name)")
    for node_name, node in nodes.items():
        if node_name in ("master", "options"):
            fail(f"a node cannot be called '{node_name}'")
        if node is not None and not isinstance(node, dict):
            fail(f"node '{node_name}' must be a mapping")

    options = cfg.get("options") or {}
    if not isinstance(options, dict):
        fail("'options' must be a mapping")

    defaults = cfg.get("defaults") or {}
    if not isinstance(defaults, dict):
        fail("'defaults' must be a mapping")

    # a node's own entries override the defaults; an empty node gets only the defaults
    for node_name in nodes:
        nodes[node_name] = {**defaults, **(nodes[node_name] or {})}

    modified_file = {}
    modified_file["options"] = options
    # modified_file["defaults"] = defaults
    modified_file["master"] = master
    for node_name in nodes:
        modified_file[node_name] = nodes[node_name]

    with open(args.output_file, mode="w") as output:
        yaml.dump(modified_file, output)

    return


if __name__ == "__main__":
    main()
