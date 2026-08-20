# Haptic Test Matrix - SDW

This table provides the recommended tuning parameters to test the six core haptic conditions of the SDW system.

| Condition | Goal | Stiffness (K) | Damping (B) | Mass (M) | Friction Cancel | Profile (Z1/Z2) | Detents |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **1: Free Stick** | Weightless, zero resistance | 0 | 5.0 | 0.5 kg | 0% | Off | Off |
| **2: Progressive** | Consistent Spring Force | 2000 | 40.0 | 2.0 kg | 0% | Off | Off |
| **3: Position Profile** | Soft center, stiff walls | 0 | 60.0 | 5.0 kg | 0% | **On** (400/1200) | Off |
| **4: Detents** | "Gear Click" feedback | 0 | 100.0 | 10.0 kg | 0% | Off | **On** (60N / 3mm) |
| **5: Frictionless** | Cancel mechanical drag | 0 | 20.0 | 1.0 kg | **100%** | Off | Off |
| **6: Stability** | High mass, high damping | 0 | **450.0** | **250.0 kg** | 50% | **On** (HS=15000) | Off |

---

### Key Adjustments for "Premium" Feel:

#### 1. Tracking Gains (The "Secret Sauce")
If the stick feels **rubbery** or **spongy**, increase these. If it **jitters/vibrates**, decrease them.
*   **Tracking Kp**: Recommended `15000` for conditions 2-6. Use `4000` for Condition 1.
*   **Tracking Kd**: Recommended `150` to `200` to suppress motor resonance.

#### 2. Friction Cancellation (Power Steering)
*   To achieve **Condition 5 (Frictionless)**, you first need to run the **Hardware Wizard (Step 2)** to identify your static friction (usually ~9N). 
*   Once identified, setting `Friction Cancellation` to `1.0 (100%)` will make the heavy hardware feel like it is floating on ice.

#### 3. Slew Rate (Smoothness)
*   **Max Slew Rate**: Set to `800 N/s` for smooth testing. 
*   Increase to `3000 N/s` if you want the **Detents (Condition 4)** to feel "sharper" and more robotic.

#### 4. Hardstop Stiffness
*   For **Condition 3**, set `Hardstop Stiffness` to `12000`. This will create a "wall" at the end of travel that feels like solid metal.

### Instructions:
1. Load the parameters for one row.
2. Click **Save to Permanent Storage** in the UI.
3. Test the feel.
4. Move to the next row to see the difference in system behavior.
