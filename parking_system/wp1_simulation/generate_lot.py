import copy
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
PALETTE = [("silver", ".63 .68 .72 1"), ("blue", ".08 .25 .52 1"),
           ("white", ".86 .88 .86 1"), ("green", ".17 .38 .29 1"),
           ("red", ".62 .12 .10 1"), ("ochre", ".75 .53 .15 1")]


def add(parent, tag, value=None, **attributes):
    element = ET.SubElement(parent, tag, attributes)
    if value is not None:
        element.text = str(value)
    return element


def numbers(values):
    return " ".join(f"{v:.9f}" for v in values)


class Court:
    def __init__(self, world):
        self.world = world

    def model(self, name):
        model = add(self.world, "model", name=name)
        add(model, "static", "true")
        add(model, "pose", "0 0 0 0 0 0")
        return add(model, "link", name="body")

    def box(self, link, name, center, size, colour, collision=True, yaw=0):
        for kind in (("visual", "collision") if collision else ("visual",)):
            item = add(link, kind, name=name if kind == "visual" else name+"_collision")
            add(item, "pose", numbers([*center, 0, 0, yaw]))
            add(add(add(item, "geometry"), "box"), "size", numbers(size))
            if kind == "visual":
                add(item, "visibility_flags", 1)
                add(item, "cast_shadows", "false")
                material = add(item, "material")
                add(material, "ambient", colour)
                add(material, "diffuse", colour)
                add(material, "specular", ".08 .08 .08 1")


def compact_wheels(prototype):
    for link in prototype.findall("link"):
        for visual in list(link.findall("visual")):
            if visual.find("geometry/cylinder") is not None:
                link.remove(visual)
    visual = add(prototype.find("link"), "visual", name="shared_low_poly_wheels")
    add(add(add(visual, "geometry"), "mesh"), "uri", "model://lot_assets/compact_wheels.dae")
    add(visual, "visibility_flags", 1)
    add(visual, "cast_shadows", "false")


def fill_interval(left, right, width):
    if right <= left:
        return []
    for count in range(2, 30):
        spacing = (right-left-count*width)/(count-1)
        if .16 <= spacing <= .95:
            return np.linspace(left+width/2, right-width/2, count).tolist()
    raise ValueError(f"Cannot naturally fill parking interval {left:.2f}..{right:.2f}")


def tilt_boundaries(world, bays, case, length, width):
    """Angle the two cars beside a case so their rear ends lean into the gap.

    Each car is rotated about its front corner on the gap side, so the bay
    mouth keeps case['opening_width_m'] while the gap narrows towards the kerb.
    """
    cx, cy = case['center_m']
    row = [b for b in bays if abs(b['center_m'][1]-cy) < 2.]
    left = max((b for b in row if b['center_m'][0] < cx), key=lambda b: b['center_m'][0])
    right = min((b for b in row if b['center_m'][0] > cx), key=lambda b: b['center_m'][0])
    tilt = math.radians(case['boundary_tilt_deg'])
    for bay in (left, right):
        x, y, _ = bay['car']['position_m']; h = bay['car']['yaw_rad']
        fx, fy = x+length/2*math.cos(h), y+length/2*math.sin(h)
        corners = [(fx-k*width/2*math.sin(h), fy+k*width/2*math.cos(h)) for k in (-1, 1)]
        px, py = min(corners, key=lambda c: abs(c[0]-cx))
        best = None
        for d in (tilt, -tilt):
            c, s = math.cos(d), math.sin(d)
            nx, ny = px+c*(x-px)-s*(y-py), py+s*(x-px)+c*(y-py)
            back = abs(nx-length/2*math.cos(h+d)-cx)
            if best is None or back < best[0]: best = (back, nx, ny, h+d)
        _, nx, ny, nh = best
        bay['center_m'] = [nx, ny]
        bay['car']['position_m'] = [nx, ny, 0.]
        bay['car']['yaw_rad'] = nh
        world.find(f"model[@name='{bay['id']}']").find('pose').text = numbers([nx, ny, 0, 0, 0, nh])
    inner_back = []
    for bay in (left, right):
        x, y = bay['center_m']; h = bay['car']['yaw_rad']
        bx, by = x-length/2*math.cos(h), y-length/2*math.sin(h)
        inner_back.append(min(((bx-k*width/2*math.sin(h), by+k*width/2*math.cos(h)) for k in (-1, 1)),
                              key=lambda c: abs(c[0]-cx)))
    case['back_gap_m'] = round(inner_back[1][0]-inner_back[0][0], 3)


def offset_boundaries(world, bays, case):
    """Move the two cars beside a case towards (+) or away from (-) the aisle: [lower x, higher x]."""
    cx, cy = case['center_m']
    row = [b for b in bays if abs(b['center_m'][1]-cy) < 2.]
    left = max((b for b in row if b['center_m'][0] < cx), key=lambda b: b['center_m'][0])
    right = min((b for b in row if b['center_m'][0] > cx), key=lambda b: b['center_m'][0])
    toward = 1 if cy < 0 else -1
    for bay, offset in zip((left, right), case['boundary_front_offset_m']):
        x, y, _ = bay['car']['position_m']
        y += toward*offset
        bay['center_m'] = [x, y]
        bay['car']['position_m'] = [x, y, 0.]
        world.find(f"model[@name='{bay['id']}']").find('pose').text = numbers([x, y, 0, 0, 0, bay['car']['yaw_rad']])


def derive_layout(design, robot):
    length, width = robot['footprint_size_m']
    aisle = design['aisle_width_vehicle_ratio']*width
    inner_y = (length+design['middle_row_gap_m'])/2
    row_y = inner_y+length+aisle
    lane_y = inner_y+length/2+aisle/2
    inner_end = max(abs(x) for x in design['inner_car_centers_x_m'])+width/2
    wall_inner_x = inner_end+aisle+design['curb_width_m']
    wall_inner_y = row_y+length/2+design['wall_back_clearance_m']
    half_x = wall_inner_x+design['wall_thickness_m']/2
    half_y = wall_inner_y+design['wall_thickness_m']/2
    row_end = wall_inner_x-design['wall_end_clearance_m']
    design.update(outer_bounds_xyxy_m=[-half_x,-half_y,half_x,half_y],
                  entrance_model_pose_m_deg=[-half_x-4.,-lane_y,0.],
                  aisle_rear_y_m=[-lane_y,lane_y], parking_row_y_m=[-row_y,row_y],
                  inner_row_center_y_m=[-inner_y,inner_y], row_car_range_x_m=[-row_end,row_end],
                  bay_depth_m=length+design['wall_back_clearance_m']-design['curb_width_m']+.20,
                  aisle_width_m=aisle, end_aisle_center_x_m=inner_end+aisle/2)
    for case in design['cases']:
        case['center_m'][1] = -row_y if case['row']=='south' else row_y
    return design


def generate(root=ROOT, fully_occupied=False):
    root=Path(root)
    design=json.loads((root/'config/lot_design.json').read_text())
    robot_data=json.loads((root/'config/limo.json').read_text())
    design=derive_layout(design,robot_data)
    if fully_occupied:
        design['cases'] = []
    else:
        (root/'config/lot_design.json').write_text(json.dumps(design,indent=2)+'\n')
    left,bottom,right,top=design['outer_bounds_xyxy_m']
    half_x,half_y=right,top
    wall_t=design['wall_thickness_m'];curb_w=design['curb_width_m']
    wall_h=design['wall_height_m'];curb_h=design['curb_height_m']
    south_y,north_y=design['parking_row_y_m'];lane_s,lane_n=design['aisle_rear_y_m']
    entry_width=design['entrance_width_m'];entry_length=design['entrance_length_m']
    entry_low,entry_high=lane_s-entry_width/2,lane_s+entry_width/2
    template=ET.parse(root/'models/lot_assets/scene_template.sdf').getroot().find('world')
    sdf=ET.Element('sdf',version='1.9');world=add(sdf,'world',name='parking_lot')
    for node in template:
        if node.tag not in {'model','actor'}:world.append(copy.deepcopy(node))
    world.find('scene/shadows').text='false'
    for camera in world.findall('gui/plugin/camera_pose'):camera.text='-49 -45 48 0 .64 .72'
    builder=Court(world)
    ground=builder.model('ground_and_asphalt')
    builder.box(ground,'ground',(-3,0,-.26),(2*half_x+22,2*half_y+14,.4),'.42 .49 .34 1')
    builder.box(ground,'asphalt',(0,0,-.05),(2*half_x,2*half_y,.1),'.32 .34 .35 1')
    builder.box(ground,'entrance',(left-entry_length/2,lane_s,-.05),(entry_length,entry_width,.1),'.32 .34 .35 1')
    walls=builder.model('perimeter_walls')
    for name,center,size in [
        ('north',(0,top,wall_h/2),(2*half_x+wall_t,wall_t,wall_h)),
        ('south',(0,bottom,wall_h/2),(2*half_x+wall_t,wall_t,wall_h)),
        ('east',(right,0,wall_h/2),(wall_t,2*half_y,wall_h)),
        ('west_upper',(left,(entry_high+top)/2,wall_h/2),(wall_t,top-entry_high,wall_h)),
        ('west_lower',(left,(bottom+entry_low)/2,wall_h/2),(wall_t,entry_low-bottom,wall_h))]:
        builder.box(walls,name,center,size,'.65 .66 .61 1')
    curbs=builder.model('parking_curbs')
    wall_inner_x=half_x-wall_t/2;wall_inner_y=half_y-wall_t/2
    for name,center,size in [
        ('north',(0,wall_inner_y-curb_w/2,curb_h/2),(2*wall_inner_x,curb_w,curb_h)),
        ('south',(0,-wall_inner_y+curb_w/2,curb_h/2),(2*wall_inner_x,curb_w,curb_h)),
        ('east',(wall_inner_x-curb_w/2,0,curb_h/2),(curb_w,2*wall_inner_y,curb_h)),
        ('west_upper',(-wall_inner_x+curb_w/2,(entry_high+top)/2,curb_h/2),(curb_w,top-entry_high,curb_h)),
        ('west_lower',(-wall_inner_x+curb_w/2,(bottom+entry_low)/2,curb_h/2),(curb_w,entry_low-bottom,curb_h)),
        ('entry_north',(left-entry_length/2,entry_high,curb_h/2),(entry_length,curb_w,curb_h)),
        ('entry_south',(left-entry_length/2,entry_low,curb_h/2),(entry_length,curb_w,curb_h))]:
        builder.box(curbs,name,center,size,'.73 .73 .68 1')
    prototype=copy.deepcopy(template.find("model[@name='parked_compact_template']"))
    compact_wheels(prototype)
    keep_visuals={'body','cabin','windshield','rear_window','mirror_left','mirror_right','shared_low_poly_wheels'}
    for link in prototype.findall('link'):
        for visual in list(link.findall('visual')):
            if visual.get('name') not in keep_visuals:link.remove(visual)
    body=prototype.find("link/visual[@name='body']")
    p=list(map(float,body.findtext('pose').split()));size=list(map(float,body.findtext('geometry/box/size').split()))
    top=p[2]+size[2]/2;p[2]=(top+.05)/2;size[2]=top-.05
    body.find('pose').text=numbers(p);body.find('geometry/box/size').text=numbers(size)
    for link in prototype.findall('link'):
        for collision in list(link.findall('collision')):link.remove(collision)
    length,width=robot_data['footprint_size_m']
    body_size=list(map(float,body.findtext('geometry/box/size').split()))
    body_size[0],body_size[1]=length,width
    body.find('geometry/box/size').text=numbers(body_size)
    collision=add(prototype.find('link'),'collision',name='parked_vehicle_envelope')
    add(collision,'pose',numbers([0,0,.7675,0,0,0]))
    add(add(add(collision,'geometry'),'box'),'size',numbers([length,width,1.535]))
    bays=[]
    def car(row,index,x,y,heading):
        model=copy.deepcopy(prototype);name=f'car_{row}_{index:02d}'
        model.set('name',name);model.find('pose').text=numbers([x,y,0,0,0,heading])
        colour,rgba=PALETTE[len(bays)%len(PALETTE)]
        old=prototype.findtext("link/visual[@name='body']/material/ambient")
        for material in model.findall('.//visual/material'):
            if material.findtext('ambient')==old:
                material.find('ambient').text=material.find('diffuse').text=rgba
        world.append(model)
        bays.append({'id':name,'row':row,'occupied':True,'center_m':[x,y],'bay_size_m':[2.4,design['bay_depth_m']],
            'car':{'model_name':name,'type':'compact','color_name':colour,'rgba':rgba,
                   'position_m':[x,y,0.],'yaw_rad':heading,'envelope_m':[length,width,1.535],
                   'body_size_m':body_size.copy()}})
    for row,y,heading in [('south',south_y,math.pi/2),('north',north_y,-math.pi/2)]:
        cases=sorted([c for c in design['cases'] if c['center_m'][1]==y],key=lambda c:c['center_m'][0])
        cursor=design['row_car_range_x_m'][0];index=0
        for case in cases:
            left=case['center_m'][0]-case['opening_width_m']/2
            for x in fill_interval(cursor,left,width):car(row,index,float(x),y,heading);index+=1
            cursor=case['center_m'][0]+case['opening_width_m']/2
        for x in fill_interval(cursor,design['row_car_range_x_m'][1],width):car(row,index,float(x),y,heading);index+=1
    for case in design['cases']:
        if case.get('boundary_tilt_deg'):tilt_boundaries(world,bays,case,length,width)
        if case.get('boundary_front_offset_m'):offset_boundaries(world,bays,case)
    inner_south, inner_north = design['inner_row_center_y_m']
    for row,y,h in [('inner_north',inner_north,math.pi/2),('inner_south',inner_south,-math.pi/2)]:
        for index,x in enumerate(design['inner_car_centers_x_m']):car(row,index,x,y,h)
    obstacles=[]
    for case in design['cases']:
        if case.get('throat_width_m') is None:continue
        x,y=case['center_m'];toward=1 if y<0 else -1
        face=y+toward*(length/2+case['throat_width_m'])
        centre=[x,face+toward*case['throat_depth_m']/2]
        size=[case['opening_width_m']+2*case['throat_margin_m'],case['throat_depth_m'],1.0]
        builder.box(builder.model(f"{case['id']}_aisle_obstacle"),'block',(*centre,.5),size,'.66 .08 .07 1')
        obstacles.append({'name':f"{case['id']}_aisle_obstacle",'case':case['id'],'centre_m':centre,'size_m':size,'yaw_rad':0.})
    spawn=design['entrance_model_pose_m_deg'];limo=copy.deepcopy(template.find("model[@name='parking_robot']"))
    limo.find('pose').text=numbers([*spawn[:2],.03,0,0,math.radians(spawn[2])])
    world.append(limo)
    axle_ahead=-robot_data['rear_axle_offset_m'][0]
    cases=[]
    for item in design['cases']:
        case=copy.deepcopy(item);x,y=case['center_m']
        row_cars=[b for b in bays if abs(b['center_m'][1]-y)<2.]
        left=max((b for b in row_cars if b['center_m'][0]<x),key=lambda b:b['center_m'][0])
        right=min((b for b in row_cars if b['center_m'][0]>x),key=lambda b:b['center_m'][0])
        case['boundary_models']=[left['id'],right['id']]
        south=y<0;lane=lane_s if south else lane_n;yaw=0. if south else math.pi
        rear_x=x-design['spawn_before_case_m'] if south else x+design['spawn_before_case_m']
        case['spawn_rear_axle']=[round(rear_x,4),round(lane,4),yaw]
        case['spawn_model_x_y_yaw_deg']=[round(rear_x+axle_ahead*math.cos(yaw),4),round(lane,4),round(math.degrees(yaw),4)]
        cases.append(case)
    ET.indent(sdf)
    filename = 'fully_occupied.sdf' if fully_occupied else 'parking_lot.sdf'
    ET.ElementTree(sdf).write(root/'worlds'/filename,encoding='utf-8',xml_declaration=True)
    truth={'purpose':design['purpose'],'world_name':'parking_lot','units':'metres/radians','scale':1.,'seed':12,
        'layout_mode':'perpendicular_loop','parking_orientation':'perpendicular','parked_car_count':len(bays),
        'bay_count':len(bays)+len(design['cases']),'bays':bays,'obstacles':obstacles,'robot':robot_data,
        'suggested_robot_spawn':{'x_m':spawn[0],'y_m':spawn[1],'yaw_deg':spawn[2]},'scenarios':cases,
        'minimum_car_clearance_m':.16,'aisle_width_m':design['aisle_width_m'],
        'aisle_width_vehicle_ratio':design['aisle_width_vehicle_ratio'],'middle_row_gap_m':design['middle_row_gap_m'],'asphalt_size_m':[2*half_x,2*half_y],'painted_markings':False}
    truth_filename = 'fully_occupied_ground_truth.json' if fully_occupied else 'scene_ground_truth.json'
    (root/'config'/truth_filename).write_text(json.dumps(truth,indent=2)+'\n')
    print(f"Generated {len(bays)} cars and {len(cases)} test cases: "+' '.join(f"{c['id']}{'+' if c['expected']=='ACCEPT' else '-'}" for c in cases))


if __name__=='__main__':generate()

