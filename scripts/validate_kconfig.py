import sys
import kconfiglib

for path in sys.argv[1:]:
    kconfiglib.Kconfig(path)
    print(f"{path}: parses OK")
