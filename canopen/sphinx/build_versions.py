#!/usr/bin/env python3
# Copyright 2026 ROS-Industrial
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""
Build the manual and the API reference of every release (from its tag) and of the current checkout.

Usage: build_versions.py <checkout of gh-pages>

Releases that are already in the output directory are not built again. To rebuild one, delete its
directories manual/<version>/ and api/<version>/ there.
"""

import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile

SPHINX = Path(__file__).resolve().parent
REPO = SPHINX.parent.parent

URL = "https://ros-industrial.github.io/ros2_canopen"

# manual/<distro>/ and api/<distro>/ redirect to the newest release of the distro. A distro with a
# branch of its own (humble) gets its releases from there, all others from master.
# manual/latest/ and api/latest/ hold the newest release of all.
# The menu lists the distros in this order.
DISTROS = ["rolling", "lyrical", "jazzy", "humble"]


def git(*args: str) -> bytes:
    return subprocess.run(["git", *args], cwd=REPO, check=True, stdout=subprocess.PIPE).stdout


def build(name: str, ref: str, out: Path):
    with tempfile.TemporaryDirectory() as tmp:
        subprocess.run(["tar", "-x", "-C", tmp], input=git("archive", ref), check=True)

        doxygen = Path(tmp, "canopen/doxygen")
        # Git stores the graphs of many versions much smaller as SVG than as PNG
        doxyfile = (doxygen / "Doxyfile").read_text()
        doxyfile += f"\nPROJECT_NUMBER = {name}\nDOT_IMAGE_FORMAT = svg\n"
        subprocess.run(["doxygen", "-"], cwd=doxygen, input=doxyfile, text=True, check=True)
        html = doxygen / "_build/html"
        for page in html.rglob("*.html"):
            tag = canonical(f"api/latest/{page.relative_to(html).as_posix()}")
            page.write_text(page.read_text().replace("</head>", f"{tag}</head>", 1))

        date = git("log", "-1", "--format=%ct", ref).decode().strip()

        # Older releases get the version menu from this checkout, too
        sphinx = Path(tmp, "canopen/sphinx")
        shutil.copy(SPHINX / "conf.py", sphinx)
        shutil.copytree(SPHINX / "_templates", sphinx / "_templates", dirs_exist_ok=True)
        index = sphinx / "index.rst"
        index.write_text(
            index.read_text().replace("/ros2_canopen/api/>", f"/ros2_canopen/api/{name}/>")
        )
        subprocess.run(
            ["sphinx-build", "-d", f"{tmp}/doctrees", sphinx, f"{tmp}/html"],
            env={**os.environ, "DOCS_VERSION": name, "SOURCE_DATE_EPOCH": date},
            check=True,
        )

        for part, html in (("api", doxygen / "_build/html"), ("manual", Path(tmp, "html"))):
            shutil.rmtree(out / part / name, ignore_errors=True)
            shutil.copytree(html, out / part / name)


def canonical(path: str) -> str:
    """Tell search engines which of the many copies of a page to show."""
    return f'<link rel="canonical" href="{URL}/{path}">'


def redirect(page: Path, target: Path, latest: str):
    url = Path(os.path.relpath(target, page.parent)).as_posix()
    page.parent.mkdir(parents=True, exist_ok=True)
    page.write_text(
        '<!DOCTYPE html><meta charset="utf-8"><title>Moved</title>'
        f"{canonical(latest)}"
        f'<script>location.replace("{url}" + location.hash)</script>'
        f'<noscript><meta http-equiv="refresh" content="0; url={url}"></noscript>'
        f'<a href="{url}">This page has moved.</a>\n'
    )


def releases(*args: str) -> list:
    """Return the release tags, newest first."""
    tags = git("tag", "--sort=-version:refname", *args).decode().split()
    return [tag for tag in tags if re.fullmatch(r"\d+\.\d+\.\d+", tag)]


def newest_release(distro: str) -> str:
    branch = f"origin/{distro}"
    has_branch = git("branch", "--remotes", "--list", branch)
    return releases("--merged", branch if has_branch else "HEAD")[0]


def main():
    out = Path(sys.argv[1]).resolve()
    all_releases = releases()

    for release in all_releases:
        if not (out / "manual" / release).exists():
            build(release, release, out)
    build("master", "HEAD", out)

    newest = {distro: newest_release(distro) for distro in DISTROS}
    for part in (out / "manual", out / "api"):
        # A copy, because a canonical address must not be a redirect
        shutil.rmtree(part / "latest", ignore_errors=True)
        shutil.copytree(part / all_releases[0], part / "latest")
        redirect(part / "index.html", part / "latest/index.html", f"{part.name}/latest/index.html")
        for distro, release in newest.items():
            shutil.rmtree(part / distro, ignore_errors=True)
            for page in (part / release).rglob("*.html"):
                path = page.relative_to(part / release)
                redirect(part / distro / path, page, f"{part.name}/latest/{path.as_posix()}")

    current = []
    for release in all_releases:
        names = [distro.title() for distro in DISTROS if newest[distro] == release]
        if names:
            current.append([release, f"{release} ({', '.join(names)})"])
    older = [[release, release] for release in all_releases if release not in newest.values()]
    menu = [
        ["Current releases", current],
        ["In development", [["master", "master"]]],
        ["Older releases", older],
    ]
    (out / "manual/versions.js").write_text(
        f"const versions = {json.dumps(menu)};\n" + (SPHINX / "versions.js").read_text()
    )


if __name__ == "__main__":
    main()
