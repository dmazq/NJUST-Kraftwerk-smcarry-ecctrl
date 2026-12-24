"""Build the actual control sources with simulated peripherals using desktop GCC."""
import subprocess
import tempfile
from pathlib import Path

root = Path(__file__).resolve().parents[1]
sources = ["tests/host_integration.c", "application/cmd/serial_cmd.c", "application/chassis/motion.c",
           "application/chassis/chassis.c", "application/arm/arm_control.c", "modules/motor/step_motor/step_motor.c"]
includes = ["tests/mock", "application", "application/arm","application/cmd","application/chassis",
            "modules/motor","modules/motor/step_motor","modules/motor/servo_motor"]
with tempfile.TemporaryDirectory() as tmp:
    executable = Path(tmp)/"sim.exe"
    subprocess.run(["gcc","-std=c11","-O2","-Wall","-Werror",*["-I"+i for i in includes],
                    *sources,"-lm","-o",str(executable)],cwd=root,check=True)
    output = subprocess.check_output([str(executable)],cwd=root,timeout=12,text=True)
    print(output)
    tools = root.parent / "tools"
    if (tools / "motion_link.py").is_file():
        import sys
        sys.path.insert(0,str(tools))
        from motion_link import parse_arm,parse_base,make_plan
        arm,base,menu = [x for x in output.splitlines() if x][:3]
        assert parse_arm(arm).x_ok and parse_base(base).state == 0
        assert all(text in menu for text in ("arm run ","arm rotate ","arm watch","diag"))
        assert make_plan("x",1,5).command=="arm run x 16000"
        print("PASS host Python parser and STM32 UART responses")
