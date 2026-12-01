import sys
sys.path.insert(0, sys.argv[1])
from cloudinit.config.schema import validate_cloudconfig_file, get_schema
import cloudinit.version as v
print("cloud-init", v.version_string())
path = sys.argv[2]
try:
    ok = validate_cloudconfig_file(path, get_schema())
    print("SCHEMA OK", path, ok)
except Exception as e:
    print("SCHEMA ERROR", type(e).__name__, e)
