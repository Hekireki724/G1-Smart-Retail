"""Prepare a standalone Linux simulator checkout. Never launch, fetch, or alter the source."""
import argparse
import ast
from hashlib import sha256
import json
from pathlib import Path
import re
import shutil
import io
import tarfile
import sys
import os
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[2]
TEAM = ROOT / "tools/team"
PORTS = ("api_port", "observer_port", "media_port", "local_web_port")
PATHS = ("conda_prefix",)
CODE = (".py", ".sh")


def require(check, reason):
    if not check:
        raise ValueError(reason)


def file_at(base, rel):
    path = base / rel
    require(not Path(rel).is_absolute() and path.resolve().is_relative_to(base), rel)
    return path


def approved_path(path):
    # Shell launch arguments and Gazebo file:// paths use a restricted character set.
    value = str(path.resolve())
    require(re.fullmatch(r"/[A-Za-z0-9_./-]+", value), "Use a simple absolute Linux path: "+value)
    return value


def config(path):
    cfg = json.loads(path.read_text(encoding="utf-8"))
    reference = json.loads((TEAM/"instance.example.json").read_text())
    require(cfg.keys() == reference.keys(), "Use the exact keys from instance.example.json")
    if not cfg['conda_prefix']:
        cfg['conda_prefix'] = os.environ.get('CONDA_PREFIX',sys.prefix)
    for key in PATHS:
        require(isinstance(cfg[key], str) and cfg[key], key)
        cfg[key] = approved_path(path.parent / Path(cfg[key]).expanduser())
    require(all(type(cfg[k]) is int and 1024 <= cfg[k] < 65536 for k in PORTS), "Invalid port")
    require(len(set(cfg[k] for k in PORTS)) == len(PORTS), "Ports must be distinct")
    domain = cfg["ros_domain_id"]
    require(type(domain) is int and 0 <= domain <= 101, "Choose a local ROS domain from 0 to 101")
    require(re.fullmatch(r"g1_team_[A-Za-z0-9_-]{1,48}", cfg["gazebo_partition"]),
            "Use an isolated g1_team_ partition")
    return cfg


def unpack(out=None):
    """Reassemble stdlib xz parts and verify the entire archive. No extractall or shell."""
    bundle = ROOT / "simulation"
    manifest = json.loads((bundle / "manifest.json").read_text(encoding="utf-8"))
    content = b''.join(file_at(bundle, part).read_bytes() for part in manifest['parts'])
    require(sha256(content).hexdigest()==manifest['sha256'], "Incorrect simulation archive")
    pending = dict(manifest['files'])
    with tarfile.open(mode="r|xz",fileobj=io.BytesIO(content)) as tf:
        for member in tf:
            rel = member.name
            require(member.isfile() and rel in pending and rel.startswith(("resources/","app/assets/")),
                    "Unexpected archive entry "+rel)
            data = tf.extractfile(member).read()
            require(sha256(data).hexdigest()==pending.pop(rel), "Incorrect asset "+rel)
            if out:
                dst = file_at(out,rel)
                dst.parent.mkdir(exist_ok=True,parents=True)
                with dst.open('xb') as f:
                    f.write(data)
    require(not pending, "Missing assets: "+str(list(pending)))
    print("Verified",len(manifest['files']),"simulation resources")


def render(rel, text, cfg, out, baseline):
    variables = {"PROJECT":approved_path(out), "MESH":cfg["mesh_dir"],
                 "SCENE":cfg["scene_dir"], "CONDA":cfg["conda_prefix"]}
    for key, value in variables.items():
        text = text.replace("@G1_" + key + "@", value)
    require("@G1_" not in text, "Unresolved path in "+rel)
    if rel == "app/locomotion/vendor/g1_29dof.xml":
        text=text.replace('meshdir="meshes"', 'meshdir="'+cfg['mesh_dir']+'"')
    if rel == "app/config/b_runtime.json":
        settings = json.loads(text)
        settings.update({key:cfg[key] for key in PORTS+("ros_domain_id", "gazebo_partition")})
        settings.update(local_api_port=cfg["api_port"], local_observer_port=cfg["observer_port"])
        return json.dumps(settings, indent=2) + "\n"
    if rel == "course" or rel.endswith(CODE):
        # Only the release's explicit service constants. No numbers in maps,
        # thresholds, telemetry, meshes or camera geometry are edited.
        text = text.replace(baseline["gazebo_partition"], cfg["gazebo_partition"])
        ports = {str(baseline[k]):str(cfg[k]) for k in PORTS}
        if rel in ("app/scripts/use_b.sh", "app/launch/g1_codex.launch.py",
                   "app/codex_g1/district.py", "app/codex_g1/course_arms.py"):
            ports[str(baseline["ros_domain_id"])] = str(cfg["ros_domain_id"])
        if rel in ("course","verify_task.py","app/codex_g1/environment_adapter.py",
                   "app/codex_g1/district.py","app/codex_g1/course_arms.py",
                   "app/scripts/use_b.sh","app/scripts/start_b.sh","app/launch/g1_codex.launch.py",
                   "app/drivers/media_agent.py","app/drivers/g1_overhead_service.py"):
            text = re.sub(r"(?<![\w.])(?:"+"|".join(ports)+r")(?![\w.])",lambda m:ports[m[0]], text)
        if rel.endswith(".py") or rel=="course":
            ast.parse(text, filename=rel)
    return text


def materialize(out, cfg):
    baseline = json.loads((ROOT/"app/config/b_runtime.json").read_text())
    manifest = json.loads((TEAM/"snapshot.json").read_text())
    require(not out.exists() and not out.is_relative_to(ROOT), "Choose a fresh path outside the repository")
    approved_path(out)
    out.mkdir(parents=True)
    cfg['mesh_dir']=str(out/'resources/meshes')
    cfg['scene_dir']=str(out/'resources/scene')
    unpack(out)
    for rel in manifest:
        if rel.startswith(("tools/", "simulation/", ".")) or rel=="README.md":
            continue
        src = file_at(ROOT, rel)
        path = file_at(out, rel)
        path.parent.mkdir(parents=True,exist_ok=True)
        if rel=="course" or src.suffix in CODE+(".json", ".sdf", ".urdf", ".xml"):
            text = render(rel, src.read_text(encoding="utf-8"), cfg, out, baseline)
            path.write_text(text, encoding="utf-8")
        else:
            shutil.copyfile(src,path)
        if rel=="course" or rel.endswith(".sh"):
            path.chmod(0o750)
    for base in ('app/runtime/locomotion/logs','app/runtime/media','app/runtime/course','app/runtime/verification'):
        (out/base).mkdir(parents=True,exist_ok=True)
    for rel in ("navigation/g1_navigation.urdf","navigation/g1_navigation_planar.sdf",
                "app/runtime/locomotion/models/g1_walking.sdf"):
        for mesh in ET.parse(out/rel).iter("mesh"):
            uri = mesh.get("filename") or mesh.findtext("uri") or ""
            target = Path(uri.removeprefix("file://"))
            require(target.is_relative_to(out) and target.is_file(), "Unresolved mesh "+uri)
    print("Prepared",out,"without starting a service")


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("config",type=Path,nargs="?",default=TEAM/"instance.example.json")
    cli.add_argument("--output",type=Path)
    cli.add_argument("--templates-only",action="store_true",
                     help="Skip environment check. Still verify and install bundled assets.")
    args=cli.parse_args()
    cfg=config(args.config.resolve())
    if not args.templates_only:
        missing=[name for name in ("python","ros2","gz") if not (Path(cfg["conda_prefix"])/"bin"/name).is_file()]
        if missing:
            raise SystemExit("Missing in selected Linux environment: "+", ".join(missing))
    if args.output:
        materialize(args.output.resolve(),cfg)
    else:
        unpack()
        print("Configuration OK. No files written.")


if __name__=="__main__":
    main()
