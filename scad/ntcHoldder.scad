include </home/mouse/scad/mylib.scad>

h=40;
w=22;;
d1 = 107;
d2 = 132;
mid = (d2+d1)/2;
ntcDia = 5;

difference() {
    translate([mid/2,0,h/2])
    hull() {
        xBar([w,w,h],5);
        
        for(side=[-1,1])
            translate([side*w/2,0,0])
                cylinder(h=h,d=ntcDia+4.8,center=true);
    }
    
    translate([mid/2,0,h/2])    
        for(side=[-1,1])    
            translate([side*w/2,0,0])
                cylinder(h+0.1,d=ntcDia,center=true);
    
    translate([0,0,4.8])
        bushing(o=d2,i=d1,h=40);
}