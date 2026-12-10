"""构建 Windows 接收端配置程序及只读串口后端。--test 不访问真实串口。"""
import argparse
import os
from pathlib import Path
import subprocess


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--test", action="store_true", help="运行模拟接收端回归")
    args = parser.parse_args()
    here = Path(__file__).resolve().parent
    out = here.parents[1] / "build" / "LoRaLab"
    out.mkdir(parents=True, exist_ok=True)
    compiler = Path(os.environ["SystemRoot"]) / "Microsoft.NET/Framework/v4.0.30319/csc.exe"
    common = [str(compiler), "/nologo", "/warnaserror+", "/optimize+", "/target:exe",
              "/platform:anycpu", "/codepage:65001"]
    sources = [str(here.parent / "E22Configurator" / "E22Protocol.cs"),
               str(here / "ReceiverSetup.cs")]
    executable = out / "ReceiverSetup.exe"
    subprocess.run([*common, f"/out:{executable}", *sources], check=True)
    reader = out / "ReceiverStream.exe"
    subprocess.run([*common, f"/out:{reader}", str(here / "ReceiverStream.cs")], check=True)
    if args.test:
        checks = out / "ReceiverChecks.exe"
        subprocess.run([*common, f"/out:{checks}", "/main:Eastway.Radio.ReceiverChecks",
                        *sources, str(here / "ReceiverChecks.cs")], check=True)
        subprocess.run([str(checks)], cwd=out, check=True)
        # 非法端口必须在创建串口对象前拒绝，只允许在 stderr 打印诊断。
        invalid = subprocess.run([str(reader), "invalid", "9600"], capture_output=True)
        if invalid.returncode != 2 or invalid.stdout or b"Usage:" not in invalid.stderr:
            raise RuntimeError("ReceiverStream input check failed")
        print("ReceiverStream invalid input PASS (no serial access)")
    print(executable)
    print(reader)


if __name__ == "__main__":
    main()
