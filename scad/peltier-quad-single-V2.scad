include <BOSL2/std.scad>
include <BOSL2/threading.scad>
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

module span(width,n=2) {
	for(x=[-width/2: width/(n-1) : width/2 ])
		translate([x,0,0])
			children();
}

module grid(width,depth,cols,rows) {
	spacing_x= (cols != 1) ? width/(cols-1) : 0;
	spacing_y= (rows != 1) ? depth/(rows-1) : 0;
	
	grid_width  = (cols-1) * spacing_x;    
	grid_height = (rows-1) * spacing_y;
    
	translate([-grid_width / 2,-grid_height / 2,0]) 
		for (row = [0 : rows - 1])
		for (col = [0 : cols - 1]) 
			translate([col * spacing_x,row * spacing_y,0])
				children();              
}


// ---- End of inlined helpers ----

/*
This creates a nxn peliter frame for 40mm water blocks with screwdown compression.

You can use it make make a from to hold two waterblocks per peliter or 1 water block per peliter and one copper plate / heat sink.
*/

// border size
$fn=90;
$slop = 0.075;

ws = 0.4*24;
echo(ws);
numRows = 1;
numCols = 4;
coolerSize = 41;
pWidth = numCols * (coolerSize + ws);
pDepth = numRows * (coolerSize + ws); 

echo("tw: ",pWidth);
echo("td: ",pDepth);

tubeWidth = 50.8+0.5;
tubeDepth = 25.6+0.5;
tDia = 40;
tPitch=2;
tStarts=1;
tLen = 20;

hsAndCooler = 12+3.4/2;
inplace=false;
th = hsAndCooler*2+20;

showFrameBottom = false;
showFrameTop = false;
showPlugs = true;
showPlateMount = false;
showVortexTank = false;
showFanAndRad = false;

if(showFrameBottom)
translate([(inplace) ? 0: pWidth/1.6,0,10]) {
	threadedPlate();
	waterBlockPlate();
}

if(showFrameTop)
translate([
(inplace) ? 0:-pWidth/1.6,
0,
(inplace) ? hsAndCooler*2+10:10
])
rotate([0,(inplace) ? 180 : 0,0]) {
	threadedPlate(side=-1);
	waterBlockPlate();
}

if(showFrameTop)
	translate([0,-pDepth*1.5,0])	
		plateCap();

if(showPlugs)
translate([0,pDepth*1.5,0])			
	//coolerGrid()
		plug();



module plugHoles(top,bot,span,h) {
	for(side=[0,1])
		rotate([0,0,side*180])
		translate([span/2,0,0])
		hull() {
			translate([(top-bot)/2,0,h-0.1])
				cube([top,top,0.2],center=true);
			translate([0,0,0])
				cube([bot,bot,0.2],center=true);
		}
}
module plug() {
	translate([0,0,8.01/2])
		 {
			difference() {
				union() {
			//		translate([0,0,-(8/2+8/2)])
			//			cylinder(h=8,d=tDia+5,center=true);
				
					threaded_rod(l=8.001, pitch=tPitch, d=tDia-0.8,starts=tStarts,anchor=BOTTOM,end_len=0.5,internal=false,$fn=360);	
					
					translate([0,0,8])
					scale([1,0.6,1])
					holes(width=tDia-18,height=6,size=10,taper=-5,center=false);
				}
				
				// bottom slot 
				if(0)
				translate([0,-3,-0.001])
					cube([20,6,1.8]);
				
				plugHoles(top=3,bot=1.5,span=2.5,h=8.1);	

				sphere(d=4.5);
				//cylinder(h=99,d=6,center=true);
				// 1/2" drive square
//				translate([0,0,6])
//					cube([13,13,8.001],center=true);

			}
		}	
}
module plate(thickness) {
		cube([pWidth+ws,pDepth+ws,thickness],center=true);	
}

module plateHoles(thickness,countersink=0) {		
		// mounting holes
		grid(pWidth,pDepth,numCols+1,numRows + 1) {
			cylinder(h=99,d=3.2,center=true);
		
			// countersink holes
			if(countersink)
				translate([0,0,0])
					cylinder(h=thickness*2,d=5.6/cos(180/6),$fn=countersink,center=true);
		}
}	

// includes the 3.6 cooler module
module waterBlockPlate() {
	translate([0,0,hsAndCooler/2])
		difference() {
			plate(hsAndCooler);
			plateHoles(hsAndCooler,countersink=0);
			
			coolerGrid() {
				cube([coolerSize,coolerSize,th + 0.001],center=true);

				translate([0,coolerSize/2,0])
					span(26)
						cube([15,coolerSize,22],center=true);
						
				rotate([0,90,90]) {
					cylinder(h=99,d=4.1,center=true);
				
			//		translate([12,0,0])
			//		%holes(depth=coolerSize/2,size=2.8);
				}
			}
		}
}


module threadedPlate(side=0) {
	translate([0,0,-10/2])
		difference() {
			plate(10);
			plateHoles(10,countersink=(side == 0) ? 6:60);
			
			coolerGrid()
				threaded_rod(l=10.001, pitch=tPitch, d=tDia,starts=tStarts,anchor=CENTER,end_len=0.5,internal=true);	
		}
}

module coolerGrid() {
	echo(pWidth);
	echo(pDepth);
	echo(numCols);
	echo(numRows);
	grid(pWidth-coolerSize-ws,pDepth-coolerSize-ws,numCols,numRows) 
		children();
}




