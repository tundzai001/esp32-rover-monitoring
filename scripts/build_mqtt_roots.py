"""Regenerate ESP32 trust bundle from Mozilla roots (certifi, MPL 2.0)."""
from pathlib import Path
from struct import pack
import certifi
from cryptography import x509
from cryptography.hazmat.primitives.serialization import Encoding, PublicFormat

roots = x509.load_pem_x509_certificates(Path(certifi.where()).read_bytes())
entries = sorted((c.subject.public_bytes(), c.public_key().public_bytes(
    Encoding.DER, PublicFormat.SubjectPublicKeyInfo)) for c in roots)
bundle = pack(">H", len(entries)) + b"".join(
    pack(">HH", len(name), len(key)) + name + key for name, key in entries)
Path(__file__).resolve().parents[1].joinpath("mqtt_roots.bundle").write_bytes(bundle)
