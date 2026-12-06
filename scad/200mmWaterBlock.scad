// ---- Inlined from ebox-ears-lid.scad (only the parts this file uses) ----

$fa = 1;

$fs = ($preview) ? 1 : 0.1;

module holes( width=0.0001, depth=0.0001, height=100, size=3.5, countersunk = 0,spin=0,rotatehole=0,fn=60,taper=false,center=true)
{
	rotate([0,0,spin])
			for(x=[-width/2:width:width/2])
				for(y=[-depth/2:depth:depth/2])
					translate([x,y,0])
					{
						if(! taper)
							rotate([0,0,rotatehole])
								cylinder(h=height,d=size,center=center,$fn=fn);	
						else
							rotate([0,0,rotatehole])
								cylinder(h=height,d2=size,d1=size-taper,center=center,$fn=fn);	
						
						//	translate([0,0,-height/2])

						if(countersunk > 0 && taper) 
							translate([0,0,-height/2])
						//		rotate([0,0,spin])
									cylinder(h=countersunk/2,d2=size,d1=size+countersunk,center=center,$fn=fn);	
						
						if(countersunk > 0 && !taper) 
						{
							translate([0,0,height/2])
							//	rotate([0,0,spin])
									cylinder(h=countersunk,d=size+countersunk,center=center,$fn=fn);	
							translate([0,0,-height/2])
							//	rotate([0,0,spin])
									cylinder(h=countersunk,d=size+countersunk,center=center,$fn=fn);	
						}
					}
}

$fn = 64;

// ---- End of inlined helpers ----

width=105;

wbWidth = 41;
wbLength = 201;
wbThickness = 11;
wbPortSpacing = 27;
wbPortDia = 13;
ws = 9.6;
pThickness = 1;

hsWidth=89.5;

th = wbThickness+pThickness;

difference() {        
    translate([0,0,pThickness/2-ws/2])
    cube([width,wbLength+ws*2+10,th+ws],center=true); 
 
 
    translate([0,0,pThickness/2])    
        cube([wbWidth,wbLength,wbThickness+pThickness+0.001],center=true);

    
    for(z=[0:0.1:wbThickness])
    translate([0,wbLength/2+ws/2,z])
    rotate([90,90,0])
        holes(depth=wbPortSpacing,size=wbPortDia,height=ws+10.001);

    if(1)
    for(y=[-1:1])
        translate([0,y*73,th/2+0.5]) {
            translate([0,0,0])
                holes(width=hsWidth+3,depth=50,size=2.8);            
            holes(width=hsWidth+3,size=2.8);
            //%fan();
    }
    
    // air gap on bottom
    for(y=[-2:2])
        translate([0,y*wbLength/5,0])
            cube([35,35,wbThickness+4],center=true);
}
    
module fan() {
{
    translate([0,0,5/2])
        cube([hsWidth,69,5],center=true);
    translate([64/2-90/2+5,0,61/2])
        cube([64,66,61],center=true);
        }
}