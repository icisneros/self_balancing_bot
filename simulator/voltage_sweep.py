"""Compare controller sensitivity to assumed motor terminal voltage, offline only."""
from run import simulate


def sweep():
    print("volts,gains,initial_deg,push_deg_s,fall_s,final_deg,peak_speed_m_s")
    for v in (6, 6.6, 7.4, 8.4, 10, 11.1, 12):
        for name, scale in (("reference", 1), ("fixed2S",12/7.4), ("scaled",12/v)):
            for angle in (3, 7):
                for push in (15, 30):
                    trial = simulate(dict(motor_voltage=v, initial_angle=angle,
                                          kp=25*scale, ki=80*scale, kd=.3*scale,
                                          prime_pid=1, sample_ms=10, min_pwm=0,
                                          duration=20, push_at=2, push=push))
                    samples = trial["samples"]
                    fall = trial["summary"]["fall_time"]
                    print(v, name, angle, push, "" if fall is None else fall,
                          round(samples[-1][1], 5),
                          round(max(abs(s[5]) for s in samples), 4), sep=",")


if __name__ == "__main__":
    sweep()
