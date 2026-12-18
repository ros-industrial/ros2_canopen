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

    master = {}
    if "master" not in cfg:
        print("Found no master.")
        return
    else:
        master = cfg["master"]

    nodes = {}
    if "nodes" not in cfg:
        print("Found no nodes entry.")
        return
    else:
        nodes = cfg["nodes"]

    options = {}
    if "options" in cfg:
        options = cfg["options"]

    defaults = {}
    if "defaults" in cfg:
        defaults = cfg["defaults"]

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
