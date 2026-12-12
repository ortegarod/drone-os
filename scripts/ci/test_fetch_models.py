"""scripts/fetch_models.sh: pinned SHA-256 or no model (the detector image builds run it)."""

import hashlib
import subprocess
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
FETCH = REPO / "scripts" / "fetch_models.sh"
LOCK = REPO / "models" / "models.lock"


def _run(lock, dest):
    return subprocess.run(["bash", str(FETCH), str(dest)], env={"PATH": "/usr/bin:/bin", "MODELS_LOCK": str(lock)},
                          capture_output=True, text=True)


def _source(tmp_path, data=b"model bytes"):
    src = tmp_path / "upstream.tflite"
    src.write_bytes(data)
    return src, hashlib.sha256(data).hexdigest()


def test_fetches_a_file_with_the_pinned_hash(tmp_path):
    src, sha = _source(tmp_path)
    lock = tmp_path / "models.lock"
    lock.write_text(f"# comment\n{sha}  m.tflite  file://{src}\n")
    r = _run(lock, tmp_path / "out")
    assert r.returncode == 0, r.stderr
    assert (tmp_path / "out" / "m.tflite").read_bytes() == src.read_bytes()
    assert _run(lock, tmp_path / "out").returncode == 0     # present with the right hash: kept


def test_hash_mismatch_fails_and_leaves_nothing(tmp_path):
    src, _ = _source(tmp_path)
    lock = tmp_path / "models.lock"
    lock.write_text(f"{'0' * 64}  m.tflite  file://{src}\n")
    r = _run(lock, tmp_path / "out")
    assert r.returncode == 1 and "SHA-256 mismatch" in r.stderr
    assert list((tmp_path / "out").iterdir()) == []


def test_existing_file_with_another_hash_fails(tmp_path):
    src, sha = _source(tmp_path)
    (tmp_path / "out").mkdir()
    (tmp_path / "out" / "m.tflite").write_bytes(b"something else")
    lock = tmp_path / "models.lock"
    lock.write_text(f"{sha}  m.tflite  file://{src}\n")
    r = _run(lock, tmp_path / "out")
    assert r.returncode == 1 and "different SHA-256" in r.stderr


def test_download_failure_fails(tmp_path):
    lock = tmp_path / "models.lock"
    lock.write_text(f"{'0' * 64}  m.tflite  file://{tmp_path}/missing\n")
    assert _run(lock, tmp_path / "out").returncode == 1


def test_lock_pins_the_cpu_model_to_a_commit_and_every_build_uses_it():
    entries = [ln.split() for ln in LOCK.read_text().splitlines() if ln.strip() and not ln.startswith("#")]
    names = {e[1]: e for e in entries}
    sha, _, url = names["ssd_mobilenet_v2_coco_quant_postprocess.tflite"]
    assert len(sha) == 64 and "/104342d2d3480b3e66203073dac24f4e2dbb4c41/" in url
    assert "Apache" in LOCK.read_text()       # license checked and noted
    for dockerfile in ("docker/prod/object_detector.Dockerfile", "docker/dev/object_detector.dev.Dockerfile"):
        text = (REPO / dockerfile).read_text()
        assert "fetch_models.sh" in text, f"{dockerfile} doesn't fetch the pinned model"
        assert "ssd_mobilenet_v2_coco_quant_postprocess.tflite\"" not in text, f"{dockerfile}: model URL outside the lock"
    assert "models/ssd_mobilenet_v2_coco_quant_postprocess.tflite" in (REPO / ".gitignore").read_text()


def test_dev_detector_image_pins_its_downloads_like_prod():
    dev = (REPO / "docker" / "dev" / "object_detector.dev.Dockerfile").read_text()
    prod = (REPO / "docker" / "prod" / "object_detector.Dockerfile").read_text()
    assert dev.count("sha256sum -c") >= 2
    for key in ("EDGETPU_SHA256", "TFLITE_SHA256"):
        dev_sha = dev.split(f"ARG {key}=")[1].split()[0]
        assert f"{key}_AMD64={dev_sha}" in prod, f"{key} differs from the prod pin"
