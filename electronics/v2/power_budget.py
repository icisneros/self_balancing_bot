"""Run python3 power_budget.py for the Rev D screening table. SI units."""
# Input-equivalent allowances in mA, including the onboard linear supply.
loads = dict(K64_board=300, AGM01=20, shield_logic=30, radio=75, encoders=2*25)
iout = 0.600
assert sum(loads.values()) <= 1000*iout
pout = 5.25*iout
pin = pout/0.80
print(f"{sum(loads.values())} mA allocated, {pout:.3f} W out, {pin:.3f} W in, {pin-pout:.3f} W loss")
print("VM(V) U1(A) motor(A) pair+logic(A) reversal_screen(A)")
for n in range(55, 85):
    v = n/10
    logic = pin/v
    motor = 1.1*v/12
    print(f"{v:.1f} {logic:.3f} {motor:.3f} {logic+2*motor:.3f} {logic+4*motor:.3f}")
