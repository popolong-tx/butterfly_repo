import os
import shutil
import sys
import zipfile

# 把 classes.dex 追加进 aapt2 link 产出的 base.apk
base, dex, out = sys.argv[1], sys.argv[2], sys.argv[3]
if os.path.exists(out):
    os.remove(out)
shutil.copyfile(base, out)
with zipfile.ZipFile(out, "a") as z:
    z.write(dex, "classes.dex", compress_type=zipfile.ZIP_DEFLATED)
print("injected classes.dex ->", out, os.path.getsize(out), "bytes")
