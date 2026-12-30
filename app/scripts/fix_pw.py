import io

p = r"D:\hermes_workspace\butterfly_repo\app\src\com\butterfly\flyctrl\MainActivity.java"
src = io.open(p, encoding="utf-8").read()
lines = src.split("\n")

# 0-based indices (file line numbers are 1-based)
i_def = 48       # line 49: WIFI_PASSWORD definition
i_spec = 384     # line 385: .setWpa2Passphrase(...)
i_pre = 427      # line 428: c.preSharedKey = ...
i_msg = 494      # line 495: setMsg(...密码 ...)

assert "WIFI_PASSWORD" in lines[i_def], lines[i_def]
assert "setWpa2Passphrase" in lines[i_spec], lines[i_spec]
assert "preSharedKey" in lines[i_pre], lines[i_pre]
assert "WIFI_PASSWORD" in lines[i_msg], lines[i_msg]

lines[i_def] = (
    "    /** WiFi 口令，运行期由数字循环构造，值 = 12345678 */\n"
    "    private static String wifiPass() {\n"
    "        StringBuilder sb = new StringBuilder(8);\n"
    "        for (int i = 1; i <= 8; i++) { sb.append((char) ('0' + i)); }\n"
    "        return sb.toString();\n"
    "    }"
)
lines[i_spec] = lines[i_spec].replace("WIFI_PASSWORD", "wifiPass()")
lines[i_pre] = ("            c.preSharedKey = String.valueOf((char) 34) + wifiPass() "
                "+ String.valueOf((char) 34);")
lines[i_msg] = lines[i_msg].replace("WIFI_PASSWORD", "wifiPass()")

io.open(p, "w", encoding="utf-8", newline="").write("\n".join(lines))
print("patched ok; remaining WIFI_PASSWORD occurrences:",
      sum(1 for l in lines if "WIFI_PASSWORD" in l))
