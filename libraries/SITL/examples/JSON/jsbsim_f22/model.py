'''make a copy of the JSBSim F-22 with its own flight control system
taken out, so that the surfaces follow commands from outside'''
import os
import re
import shutil
import jsbsim

AERO_REF_X_IN = 462.0

DIRECT_FCS = '''
    <flight_control name="direct">
        <property value="0">ext/elevator-rad</property>
        <property value="0">ext/aileron-rad</property>
        <property value="0">ext/rudder-rad</property>
        <property value="0">ext/flap-norm</property>
        <property value="0">ext/lef-rad</property>
        <property value="0">ext/throttle-norm</property>
        <property value="0">ext/nozzle-left-pitch-rad</property>
        <property value="0">ext/nozzle-right-pitch-rad</property>
        <property value="0">ext/nozzle-yaw-rad</property>
        <property value="0">fcs/elevator-cmd-norm</property>
        <property value="0">fcs/pitch-trim-cmd-norm</property>
        <property value="0">fcs/speedbrake-pos-norm</property>
        <property value="0">fcs/tvc-pos-rad</property>
        <channel name="Surfaces">
            <actuator name="fcs/elevator-act">
                <input>ext/elevator-rad</input>
                <rate_limit>1.05</rate_limit>
                <clipto><min>-0.5236</min><max>0.5236</max></clipto>
                <output>fcs/elevator-pos-rad</output>
            </actuator>
            <actuator name="fcs/aileron-act">
                <input>ext/aileron-rad</input>
                <rate_limit>1.75</rate_limit>
                <clipto><min>-0.436</min><max>0.436</max></clipto>
                <output>fcs/left-aileron-pos-rad</output>
            </actuator>
            <pure_gain name="fcs/right-aileron">
                <input>fcs/left-aileron-pos-rad</input>
                <gain>-1</gain>
                <output>fcs/right-aileron-pos-rad</output>
            </pure_gain>
            <actuator name="fcs/rudder-act">
                <input>ext/rudder-rad</input>
                <rate_limit>2.1</rate_limit>
                <clipto><min>-0.5236</min><max>0.5236</max></clipto>
                <output>fcs/rudder-pos-rad</output>
            </actuator>
            <actuator name="fcs/flap-act">
                <input>ext/flap-norm</input>
                <rate_limit>0.5</rate_limit>
                <clipto><min>0</min><max>1</max></clipto>
                <output>fcs/flap-pos-norm</output>
            </actuator>
            <actuator name="fcs/lef-act">
                <input>ext/lef-rad</input>
                <rate_limit>0.6</rate_limit>
                <clipto><min>0</min><max>0.6108</max></clipto>
                <output>fcs/lef-pos-rad</output>
            </actuator>
            <pure_gain name="fcs/throttle0">
                <input>ext/throttle-norm</input>
                <gain>1</gain>
                <output>fcs/throttle-pos-norm[0]</output>
            </pure_gain>
            <pure_gain name="fcs/throttle1">
                <input>ext/throttle-norm</input>
                <gain>1</gain>
                <output>fcs/throttle-pos-norm[1]</output>
            </pure_gain>
            <actuator name="fcs/nozzle-left-act">
                <input>ext/nozzle-left-pitch-rad</input>
                <rate_limit>0.7</rate_limit>
                <clipto><min>-0.349</min><max>0.349</max></clipto>
                <output>propulsion/engine[0]/pitch-angle-rad</output>
            </actuator>
            <actuator name="fcs/nozzle-right-act">
                <input>ext/nozzle-right-pitch-rad</input>
                <rate_limit>0.7</rate_limit>
                <clipto><min>-0.349</min><max>0.349</max></clipto>
                <output>propulsion/engine[1]/pitch-angle-rad</output>
            </actuator>
            <actuator name="fcs/nozzle-yaw-act">
                <input>ext/nozzle-yaw-rad</input>
                <rate_limit>0.7</rate_limit>
                <clipto><min>-0.349</min><max>0.349</max></clipto>
                <output>propulsion/engine[0]/yaw-angle-rad</output>
                <output>propulsion/engine[1]/yaw-angle-rad</output>
            </actuator>
            <fcs_function name="fcs/thrust-normalized">
                <function>
                    <quotient>
                        <property>propulsion/engine/thrust-lbs</property>
                        <value>26550</value>
                    </quotient>
                </function>
                <clipto><min>0</min><max>1.5</max></clipto>
                <output>fcs/thrust-norm</output>
            </fcs_function>
        </channel>
    </flight_control>
'''


def make_root(directory):
    '''returns a JSBSim root directory holding the direct-control F-22'''
    source = jsbsim.get_default_root_dir()
    os.makedirs(os.path.join(directory, "aircraft", "f22direct"), exist_ok=True)
    for sub in "engine", "systems":
        target = os.path.join(directory, sub)
        if not os.path.exists(target):
            shutil.copytree(os.path.join(source, sub), target)
    xml = open(os.path.join(source, "aircraft", "f22", "f22.xml")).read()
    start = xml.index("<flight_control")
    end = xml.index("</flight_control>") + len("</flight_control>")
    xml = xml[:start] + DIRECT_FCS + xml[end:]
    # the model is unstable in pitch and relies on its own flight control
    # system. Move the aerodynamic reference point behind the centre of
    # gravity (445.7 in) to give it a positive static margin
    xml = xml.replace("<x> 417.6 </x>", "<x> %.1f </x>" % AERO_REF_X_IN)
    assert "<x> %.1f </x>" % AERO_REF_X_IN in xml
    # other systems of the model which need its flight control system
    xml = re.sub(r"<system .*?</system>", "", xml, flags=re.S)
    xml = re.sub(r"<autopilot.*?</autopilot>", "", xml, flags=re.S)
    open(os.path.join(directory, "aircraft", "f22direct", "f22direct.xml"), "w").write(xml)
    return directory
