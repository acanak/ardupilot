# JSBSim F-22 for SITL

Flies ArduPilot SITL on the F-22 model that comes with JSBSim, through
the JSON interface. It gives the Plane control laws an aircraft with
table based aerodynamics, engines with spool up time and afterburner,
rate limited actuators and a landing gear, which the built in plane
model does not have.

    pip install jsbsim
    python3 libraries/SITL/examples/JSON/jsbsim_f22/f22.py --elevrev --home-alt 584 --heading 353
    Tools/autotest/sim_vehicle.py -v ArduPlane -f JSON:127.0.0.1 \
        --add-param-file=Tools/autotest/models/plane-jsbsim-f22.parm

`--elevrev` matches the default Plane parameters of the autotest, which
reverse the elevator and rudder outputs. The Plane autotests
JSBSimF22FBWX and JSBSimF22Profiles start all of this by themselves.

## What is changed from the JSBSim model

The aircraft file is read from the installed jsbsim package and a
changed copy is written next to the other JSBSim files that are used,
nothing of JSBSim is kept in this directory.

* The flight control system of the model is taken out. It is a fly by
  wire system of its own, which would fight the one being tested. The
  surfaces follow the SITL outputs through rate limited actuators.
* The aerodynamic reference point is moved from 417.6in to 462in, behind
  the centre of gravity at 445.7in. As it comes the model is unstable in
  pitch, with a time to double of about 0.3s, and can only be flown by
  its own flight control system.
* The nozzles turn the thrust of the engines. The model has thrust
  vectoring as an aerodynamic moment which is zero without airspeed.
* The leading edge flaps follow the angle of attack, the fuel is kept
  full, and the brakes are on until the throttle is opened.

## Limits

* The lift curve of the model has three points and its peak is at 45
  degrees, there is no stall at a usual angle of attack.
* The model has one aileron and one elevator. With `--surfaces` the tail
  halves and flaperons are mixed into these as in the plane frames with
  "-surfaces", except that lowered flaps do add lift and drag here.
* The speeds are those of the full size aircraft, the parameters in
  Tools/autotest/models/plane-jsbsim-f22.parm are for 95 to 250m/s.
