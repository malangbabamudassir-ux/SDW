import json
import os

def load_settings():
    try:
        with open("settings.json", "r") as f:
            return json.load(f)
    except:
        return None

def save_settings(settings):
    with open("settings.json", "w") as f:
        json.dump(settings, f, indent=4)
    print("\n✅ settings.json updated!")

def main():
    while True:
        print("\n" + "═" * 60)
        print("   SDW — ULTIMATE FEEL & CONDITION WIZARD")
        print("═" * 60)
        
        settings = load_settings()
        if not settings: break
        
        imp = settings.get("impedance", {})
        fp = settings.get("force_profile", {})
        det = settings.get("detents", {})
        
        print(f"\n[1-3] PHYSICAL FEEL")
        print(f"  1. Stiffness: {imp.get('stiffness')} N/m")
        print(f"  2. Damping:   {imp.get('damping')}")
        print(f"  3. Virt Mass: {imp.get('mass')} kg")
        
        print(f"\n[4-6] HARDWARE COMPENSATION (CONDITION 5)")
        print(f"  4. Friction Hide %: {int(imp.get('friction_comp_gain', 1.0)*100)}%")
        print(f"  5. Inertia Hide %:  {int(imp.get('inertia_comp_gain', 1.0)*100)}%")
        print(f"  6. Gravity Hide %:  {int(imp.get('gravity_comp_gain', 1.0)*100)}%")
        
        print(f"\n[7-8] ADVANCED FEATURES")
        print(f"  7. Force Profile: {'ON' if fp.get('enabled') else 'OFF'}")
        print(f"  8. Detent (Clicks)")
        
        print(f"\n  9. EXIT")
        
        choice = input("\nSelect (1-9) > ")
        
        if choice == "1":
            imp["stiffness"] = float(input("New Stiffness > "))
        elif choice == "2":
            imp["damping"] = float(input("New Damping > "))
        elif choice == "3":
            imp["mass"] = float(input("New Virtual Mass > "))
        elif choice == "4":
            imp["friction_comp_gain"] = float(input("Friction Hide (0.0 to 1.0) > "))
        elif choice == "5":
            imp["inertia_comp_gain"] = float(input("Inertia Hide (0.0 to 1.0) > "))
        elif choice == "6":
            imp["gravity_comp_gain"] = float(input("Gravity Hide (0.0 to 1.0) > "))
        elif choice == "7":
            fp["enabled"] = not fp["enabled"]
        elif choice == "8":
            print("\na. Add Detent  b. Clear All")
            d_choice = input("> ")
            if d_choice == 'a':
                p = float(input("Pos (m) > ")); w = float(input("Width (m) > ")); f = float(input("Force (N) > "))
                det.setdefault("list", []).append({"pos": p, "width": w, "force": f})
            elif d_choice == 'b': det["list"] = []
        elif choice == "9":
            break

        save_settings(settings)

if __name__ == "__main__":
    main()
