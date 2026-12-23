# 编译好的固件

仓库里不放编译好的 bin。原因：
- 源码可以直接重新编译，五个固件在 ESP-IDF v6.1.1 + NoModem commit 445aef72 下都编译通过。
- 编译产物里嵌有编译机器上的源文件绝对路径（例如 `/workspace/nomodem/repo/components/sdr_os/sdr_os.c`）。

当时实验烧录的合并固件（bootloader + 分区表 + 应用）信息如下，需要时可以作为 GitHub Release 附件发布：

| 实验 | 文件 | 大小（字节） | SHA256 |
|---|---|---|---|
| 01_sdr_demo | sdr_demo-merged.bin | 268256 | ddd28b37d8db8ffe1109a3f1cd5cab223f43550273ba98e4e975705cd5391088 |
| 02_bistatic_radar | bistatic_radar-merged.bin | 278704 | b7961dfc1b7632741b00ba6b521f71130ee80e9b4307934b48b9165e43975188 |
| 03_ota_sync | ota_sync-merged.bin | 280224 | 01d8bfced1f05fee938d0088a57593454d5fa8db1c3fa2c574ccbd1c00dda0b9 |
| 04_stepped_freq | stepped_freq-merged.bin | 283168 | 3fa7782e55ae9e14916c34545e4f939b05868f726f03cd8bc4b51e50645eb484 |
| 05_vlbi_closure | vlbi_closure-merged.bin | 830720 | b0fcf5afd475702883854fa7782f4c83cf74367ad2152cca8024ad5015f8836a |
| 05_vlbi_closure | vlbi_closure-app.bin | 765088 | 8ba76ed3d68282109841e80d9600ddbdfefcd71e306f18d24f430a932992975f |
