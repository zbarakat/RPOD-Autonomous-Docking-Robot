// Upright Romi mount for Pi Camera V2-style Arducam IMX219 (mm).
// Camera faces -Y; ribbon connector can face up or down.
// Print as oriented, base on build plate. M2x6 screws from camera front.
// Clearance bores with rear access relief for M2 nuts; 2.5 mm local thickness.
$fn=48;
hole_pitch_x=21;
hole_pitch_z=12.5;
upper_hole_z=35.5;
pilot_d=2.3; // clearance bore for M2 screws
base_w=44;
base_d=24;
base_t=3;
rail_w=5;
rail_d=5;
rail_top=38;
pad_d=2;
module slot(x){
  hull(){for(y=[5,15]) translate([x,y,-1]) cylinder(h=base_t+2,d=4.5);}
}
module gusset(x){
  // triangular support from the rear of the rail to the base
  hull(){
    translate([x-rail_w/2,4.8,2.5]) cube([rail_w,10,0.8]);
    translate([x-rail_w/2,4.8,17]) cube([rail_w,0.5,0.8]);
  }
}
module rail(x){
  translate([x-rail_w/2,0,2.5]) cube([rail_w,rail_d,rail_top-2.5]);
  // 45-degree lower transition to each small PCB contact pad
  for(z=[upper_hole_z-hole_pitch_z,upper_hole_z]){
    hull(){
      translate([x-2.4,-pad_d,z-2.4]) cube([4.8,pad_d+0.2,4.8]);
      translate([x-2.4,0,z-4.4]) cube([4.8,0.4,0.5]);
    }
  }
  gusset(x);
}
difference(){
  union(){
    translate([-base_w/2,-4,0]) cube([base_w,base_d,base_t]);
    for(x=[-hole_pitch_x/2,hole_pitch_x/2]) rail(x);
  }
  for(x=[-hole_pitch_x/2,hole_pitch_x/2])
    for(z=[upper_hole_z-hole_pitch_z,upper_hole_z])
      translate([x,-3,z]) rotate([-90,0,0]) cylinder(h=9,d=pilot_d);
  // Rear access relief: from y=0.5 to back, leaving 2.5 mm from pad face y=-2.
  for(x=[-hole_pitch_x/2,hole_pitch_x/2])
    for(z=[upper_hole_z-hole_pitch_z,upper_hole_z])
      translate([x-3,0.5,z-2.6]) cube([6,6,5.2]);
  for(x=[-17.5,17.5]) slot(x);
}
