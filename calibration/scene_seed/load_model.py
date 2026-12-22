"""Offline only. Restore the unfused wrist before adding the panel gravity once."""
import math

# model/ros2_description/urdf/openarm_omnihand.urdf, openarm_right_link7.
# Stored here as the Ubuntu sparse checkout does not include ros2_description.
WRIST_KG = .10148072681317376
WRIST_COM = "5.48432399414734e-07 .0134977151519618 .0275479674843849"
WRIST_INERTIA = ("8.2311766358083e-05 6.51433209929553e-05 4.83590423529108e-05 "
                 "6.57156384681072e-10 -9.7076011732156e-10 2.4457633242364e-05")


def restore_wrist(arm, config):
    if any(config.get(k) is not None for k in ("link7_total_mass_kg", "link7_com_m")):
        raise ValueError("Custom link7 payload conflicts with offline bare-wrist model")
    inertial = arm.find("inertial")
    fused = WRIST_KG + .015 + .1594 + .040
    if not math.isclose(float(inertial.get("mass")), fused, abs_tol=1e-10):
        raise ValueError("Unexpected fused link7 mass; review URDF")
    inertial.attrib.clear()
    inertial.attrib.update(mass=str(WRIST_KG), pos=WRIST_COM, fullinertia=WRIST_INERTIA)
    for part in list(arm):
        if "omnihand_adapter" in part.get("name", ""):
            arm.remove(part)
