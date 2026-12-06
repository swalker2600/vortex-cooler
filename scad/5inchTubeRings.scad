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

module bushing(h,o,i,taper=0,ifn=0,ofn=0,center=false) {
	translate([0,0, (center) ? -h/2 : 0])
	difference() {
		if(taper) {
			cylinder(h=h,d1=o+taper,d2=o,$fn=ofn);
		} else {
			cylinder(h=h,d=o,$fn=ofn);
		}
		
		translate([0,0,-0.01])
		if(taper) {
			cylinder(h=h+0.02,d1=i+taper,d2=i,$fn=ifn);
		} else {	
			if(i)
				cylinder(h=h+0.02,d=i,$fn=ifn);
		}
	}
}

$fn = 64;

// ---- End of inlined helpers ----

dia = 131;
ws = 2.4;

intersection() {
	bushing(i=dia,o=dia+ws*2,h=20,center=true);

	translate([dia/2-30,0,0])
		hull()
			rotate([0,90,90])
				holes(depth=dia,size=20,height=199);
}	