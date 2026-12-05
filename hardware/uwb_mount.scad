// Bracket that holds the ESP32 + DWM3000 board in a vertical plane.
//
// The foot has the same hole pattern as the board. Thus the bracket goes on
// the flat mount (or on any plate) where the board was, with the same
// screws. The board goes on the four posts of the upright plate.
//
// MEASURE YOUR BOARD and set the first five values. The defaults are
// estimates from a photograph.
//
// Render:  openscad -o uwb_mount.stl uwb_mount.scad
//          openscad -o uwb_mount.stl -D 'orientation="landscape"' uwb_mount.scad
// Print as modelled, with the foot on the bed. The posts are short and
// print without supports on most printers.

/* [Board] */
board_len = 55;    // long side of the board [mm]
board_wid = 25;    // short side of the board [mm]
hole_dy = 50;      // distance between the mounting holes along the long side
hole_dx = 20;      // distance between the mounting holes along the short side
hole_d = 2.7;      // diameter of the screw holes (2.7: M2.5, 3.2: M3)

/* [Orientation] */
// "portrait": the long side of the board is vertical.
// "landscape": the long side is horizontal.
// The two modules of a link must have the same orientation.
orientation = "portrait";

/* [Bracket] */
plate_t = 3;       // thickness of the upright plate
foot_t = 4;        // thickness of the foot
margin = 4;        // plate around the board
lift = 12;         // from the top of the foot to the lower edge of the board
post_h = 5;        // height of the posts: space for the parts on the back
post_d = 6.5;      // diameter of the posts
frame_w = 7;       // width of the frame of the upright plate; 0: solid plate
foot_hole_inset = 6;  // from the upright plate to the first holes of the foot
tripod_hole_d = 6.6;  // hole for a 1/4 inch tripod screw; 0: no hole

$fn = 48;
eps = 0.01;

portrait = orientation == "portrait";
board_h = portrait ? board_len : board_wid;   // vertical size of the board
board_w = portrait ? board_wid : board_len;   // horizontal size of the board
hole_z = portrait ? hole_dy : hole_dx;
hole_x = portrait ? hole_dx : hole_dy;

up_w = board_w + 2 * margin;
up_h = foot_t + lift + board_h + margin;
board_cz = foot_t + lift + board_h / 2;       // height of the board centre

foot_w = board_wid + 2 * margin;
foot_len = foot_hole_inset + hole_dy + foot_hole_inset;
gusset_len = foot_len * 0.55;
// A gusset in front of the opening of the frame stops below the opening.
gusset_in_opening = frame_w > 0 && foot_w / 2 - plate_t < up_w / 2 - frame_w;
gusset_h = gusset_in_opening ? lift + frame_w - margin : (up_h - foot_t) * 0.6;

// The upright plate is in the x-z plane from y = 0 to y = plate_t. The board
// is on the +y side. The foot goes to the -y side.
module upright() {
  difference() {
    translate([-up_w / 2, 0, 0]) cube([up_w, plate_t, up_h]);
    if (frame_w > 0)
      translate([-board_w / 2 - margin + frame_w, -eps, foot_t + lift + frame_w - margin])
        cube([up_w - 2 * frame_w, plate_t + 2 * eps, board_h + 2 * margin - 2 * frame_w]);
  }
  // Corner pads, so that the posts stand on material with an open frame.
  for (sx = [-1, 1], sz = [-1, 1])
    translate([sx * hole_x / 2, 0, board_cz + sz * hole_z / 2])
      rotate([-90, 0, 0]) cylinder(d = post_d + 4, h = plate_t);
}

module posts() {
  for (sx = [-1, 1], sz = [-1, 1])
    translate([sx * hole_x / 2, plate_t - eps, board_cz + sz * hole_z / 2])
      rotate([-90, 0, 0]) cylinder(d = post_d, h = post_h);
}

module board_holes() {
  for (sx = [-1, 1], sz = [-1, 1])
    translate([sx * hole_x / 2, -eps, board_cz + sz * hole_z / 2])
      rotate([-90, 0, 0]) cylinder(d = hole_d, h = plate_t + post_h + 2 * eps);
}

module foot() {
  difference() {
    translate([-foot_w / 2, -foot_len, 0]) cube([foot_w, foot_len + plate_t, foot_t]);
    for (sx = [-1, 1], y = [-foot_hole_inset, -foot_hole_inset - hole_dy])
      translate([sx * hole_dx / 2, y, -eps]) cylinder(d = hole_d, h = foot_t + 2 * eps);
    if (tripod_hole_d > 0)
      translate([0, -foot_len / 2, -eps]) cylinder(d = tripod_hole_d, h = foot_t + 2 * eps);
  }
}

module gussets() {
  for (sx = [-1, 1])
    translate([sx * (foot_w / 2 - plate_t / 2), 0, foot_t - eps])
      rotate([90, 0, 90])
        linear_extrude(height = plate_t, center = true)
          polygon([[eps, 0], [-gusset_len, 0], [eps, gusset_h]]);
}

module bracket() {
  difference() {
    union() {
      upright();
      posts();
      foot();
      gussets();
    }
    board_holes();
  }
}

// Outline of the board, for a check of the fit in the preview only.
module board_ghost() {
  %translate([-board_w / 2, plate_t + post_h, board_cz - board_h / 2])
    cube([board_w, 1.6, board_h]);
}

bracket();
board_ghost();
