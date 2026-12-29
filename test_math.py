#!/usr/bin/env python3
"""Самопроверка инвариантов ШИМ, dead-time и синуса из elka/elka.ino."""
import re
from pathlib import Path

src = Path(__file__).with_name("elka").joinpath("elka.ino").read_text(encoding="utf-8")

def get_define(name: str) -> int:
    m = re.search(rf"#define\s+{name}\s+(\d+)U?", src)
    assert m, f"Не найден #define {name}"
    return int(m.group(1))

def get_array(name: str) -> list[int]:
    m = re.search(rf"{name}\s*\[\d+\]\s*=\s*\{{([^}}]+)\}}", src)
    assert m, f"Не найден массив {name}"
    return [int(x.strip()) for x in m.group(1).split(",") if x.strip()]

PWM_PER = get_define("PWM_PER")
PWM_MAX = get_define("PWM_MAX")
kBrightScale = get_array("kBrightScale")
kSinQ = get_array("kSinQ")

assert len(kSinQ) == 65, f"Ожидалось 65 элементов kSinQ, получено {len(kSinQ)}"
assert len(kBrightScale) == 8, f"Ожидалось 8 уровней яркости, получено {len(kBrightScale)}"

# 1. Dead-time >= 8 мкс при 10 МГц (80 тиков)
dead_ticks = PWM_PER - 2 * PWM_MAX
assert dead_ticks >= 80, f"Dead-time слишком мал: {dead_ticks} тиков"

# 2. Проверка toPwm и CMP0BUF / CMP1BUF для всех входов 0..255 и всех уровней яркости
def to_pwm(val: int, scale: int) -> int:
    if val == 0:
        return 0
    scaled = (val * (scale + 1)) >> 8
    if scaled == 0:
        scaled = 1
    pwm = ((scaled * scaled) * (PWM_MAX + 4)) >> 16
    if pwm == 0:
        pwm = 1
    if pwm > PWM_MAX:
        pwm = PWM_MAX
    return pwm

for scale in kBrightScale:
    assert to_pwm(0, scale) == 0
    prev = 0
    for val in range(1, 256):
        p = to_pwm(val, scale)
        assert 1 <= p <= PWM_MAX, f"Выход за PWM_MAX: val={val} scale={scale} -> {p}"
        assert p >= prev, f"Немонотонность toPwm: val={val} scale={scale} {p} < {prev}"
        prev = p
        cmp0 = p
        cmp1 = PWM_PER - p
        assert cmp1 - cmp0 >= dead_ticks, f"Нарушен dead-time: cmp0={cmp0} cmp1={cmp1}"
assert to_pwm(255, 255) == PWM_MAX, f"Макс. яркость должна быть {PWM_MAX}"

# 3. Проверка waveSin9: чистый 0 в минимуме, 255 в максимуме, без скачков > 4 за тик
def wave_sin(phase: int) -> int:
    phase &= 0xFF
    if phase < 64:
        return 127 - (kSinQ[64 - phase] >> 1)
    if phase < 128:
        return 128 + (kSinQ[phase - 64] >> 1)
    if phase < 192:
        return 128 + (kSinQ[192 - phase] >> 1)
    return 127 - (kSinQ[phase - 192] >> 1)

def wave_sin9(p9: int) -> int:
    hi = (p9 >> 1) & 0xFF
    v0 = wave_sin(hi)
    if p9 & 1:
        return (v0 + wave_sin((hi + 1) & 0xFF)) >> 1
    return v0

vals = [wave_sin9(p) for p in range(512)]
assert min(vals) == 0, f"Минимум waveSin9={min(vals)}, ожидался 0"
assert max(vals) == 255, f"Максимум waveSin9={max(vals)}, ожидался 255"
max_jump = max(abs(vals[i] - vals[(i - 1) % 512]) for i in range(512))
assert max_jump <= 4, f"Слишком резкий скачок в waveSin9: {max_jump}"

print(f"OK: PWM_PER={PWM_PER}, PWM_MAX={PWM_MAX}, dead-time={dead_ticks} тиков ({dead_ticks*0.1:.1f} мкс @ 10MHz), waveSin9=[0..255] max_jump={max_jump}")
