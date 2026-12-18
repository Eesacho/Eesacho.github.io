import numpy as np
import matplotlib.pyplot as plt


table = {
    "5050":      {"pull": [495, 665, 821, 1036, 1223, 1498],
                  "power": [126.9, 197.3, 273.3, 387.5, 503.7, 633.0]},
    "5.1x3.1x3": {"pull": [483, 622, 799, 1051, 1189, 1391],
                  "power": [117.3, 174.9, 245.6, 341.6, 444.0, 570.9]},
    "5045":      {"pull": [476, 636, 792, 1008, 1207, 1465],
                  "power": [108.8, 164.3, 231.5, 312.8, 403.5, 512.3]},
    "5043":      {"pull": [457, 619, 765, 982, 1195, 1398],
                  "power": [122.7, 174.9, 244.5, 341.6, 442.9, 567.7]},
    "6045":      {"pull": [648, 798, 1042, 1315, 1496, 1679],
                  "power": [149.3, 221.9, 310.7, 417.3, 546.4, 682.1]},
}

fits = {}
for prop, data in table.items():
    T = np.array(data["pull"])
    P = np.array(data["power"])
    n, log_k = np.polyfit(np.log(T), np.log(P), 1)
    k = np.exp(log_k)

    P_fit = k * T**n
    r2 = 1 - np.sum((P - P_fit)**2) / np.sum((P - P.mean())**2)

    fits[prop] = (k, n)
    print(f"{prop:10s}  P = {k:.4f} * T^{n:.3f}   R^2 = {r2:.4f}")


#Calculate the electrical power (W) one motor needs to make thrust_g grams of thrust.
def power_per_motor(thrust_g, prop):
    """Electrical power (W) one motor needs to make thrust_g grams of thrust."""
    k, n = fits[prop]
    return k * thrust_g**n


T_line = np.linspace(100, 1700, 200)
for prop, data in table.items():
    k, n = fits[prop]
    line, = plt.plot(T_line, k * T_line**n, label=prop)
    plt.scatter(data["pull"], data["power"], color=line.get_color())
plt.axvspan(100, 200, alpha=0.15, color="grey", label="hover range (extrapolated)")
plt.xlabel("Thrust per motor (g)")
plt.ylabel("Electrical power per motor (W)")
plt.title("XING 2207 power vs thrust, P = k T^n fits")
plt.legend()
plt.grid(alpha=0.3)
plt.show()

# ---------------- Endurance model ----------------
DRY_MASS_G = 300       # quadcopter mass EXCLUDING the battery (g)
V_NOM = 11.5           # 3S nominal voltage (V) as per handbook
USABLE = 0.8           # only use 80% of the capacity (stop at about 3.5 V per cell)
AVIONICS_W = 3.0       # flight controller, receiver, ESC electronics (W)
MISSION_FACTOR = 1.15  # obstacle course needs about 15% more power than hovering
SAFETY_MARGIN = 0.85   # keep 15% in reserve for model uncertainty

batteries = {          # name: (capacity in Ah, mass in g)
    "850 mAh GNB":    (0.85, 80),
    "1300 mAh Tattu": (1.30, 120),
    "1550 mAh Tattu": (1.55, 135),
    "2200 mAh GNB":   (2.20, 178),
}

def endurance(auw_g, prop, capacity_ah):
    """Returns hover current (A), hover time (min) and mission time (min)."""
    thrust_per_motor = auw_g / 4                                    # g
    total_power = 4 * power_per_motor(thrust_per_motor, prop) + AVIONICS_W   # W
    current = total_power / V_NOM                                   # A
    energy_wh = capacity_ah * USABLE * V_NOM                        # Wh
    hover_min = energy_wh / total_power * 60                        # min
    mission_min = hover_min / MISSION_FACTOR * SAFETY_MARGIN        # min
    return current, hover_min, mission_min


# Every battery on the same 260 g airframe: all up weight = airframe + battery
print(f"\nAirframe mass (no battery): {DRY_MASS_G} g")
print(f"\n{'Battery':16s} {'AUW (g)':>8s} {'Thrust/motor (g)':>17s} {'Current (A)':>12s} {'Hover (min)':>12s} {'Mission (min)':>14s}  7 min?")
for name, (cap, mass) in batteries.items():
    auw = DRY_MASS_G + mass
    I, t_hover, t_mission = endurance(auw, "5.1x3.1x3", cap)
    ok = "PASS" if t_mission >= 7 else "fail"
    print(f"{name:16s} {auw:8.0f} {auw/4:17.1f} {I:12.1f} {t_hover:12.1f} {t_mission:14.1f}  {ok}")
