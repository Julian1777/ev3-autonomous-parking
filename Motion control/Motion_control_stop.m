function mc = Motion_control_stop(mc)

%MC_STOP  Zero the speed reference and integrators (function to be called during parked state / or changes where speed should be at 0).

mc.v_ref = 0;
mc.I = [0; 0]; %wipes the accumulated PI integral for both wheels 

end


d