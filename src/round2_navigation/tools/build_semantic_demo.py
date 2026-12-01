#!/usr/bin/env python3
"""Offline schematic: texture region fitting + SDF collisions with saved model poses.
Not SLAM, not a live ground-truth navigation provider. No source assets modified.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from PIL import Image, ImageDraw
from scipy.ndimage import label, binary_fill_holes
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation

RES = 0.05
WIDTH, HEIGHT = 1200, 800
ORIGIN = (-30.0, -20.0)


def polygon_mask(points):
    image = Image.new('1', (WIDTH, HEIGHT))
    # Draw in image coordinates; ROS cell centers are offset by half a cell.
    coords = [((x - ORIGIN[0]) / RES - 0.5, (20.0 - y) / RES - 0.5) for x, y in points]
    ImageDraw.Draw(image).polygon(coords, fill=1)
    return np.asarray(image, dtype=bool)


def index(x, y):
    return int((20.0-y)/RES), int((x+30.0)/RES)


def transform(element):
    p = [float(v) for v in (element.findtext('pose') or '0 0 0 0 0 0').split()]
    t = np.eye(4)
    t[:3, :3] = Rotation.from_euler('xyz', p[3:]).as_matrix()
    t[:3, 3] = p[:3]
    return t


def shape_vertices(geometry):
    box = geometry.find('box/size')
    if box is not None:
        half = np.array([float(v) for v in box.text.split()])/2
        return np.array([[x,y,z] for x in [-half[0],half[0]] for y in [-half[1],half[1]] for z in [-half[2],half[2]]])
    cyl = geometry.find('cylinder')
    sphere = geometry.find('sphere')
    if cyl is not None or sphere is not None:
        radius = float((cyl if cyl is not None else sphere).findtext('radius'))
        h = float(cyl.findtext('length'))/2 if cyl is not None else radius
        # Circumscribed polygon: do not under-approximate cylindrical obstacles.
        radius /= math.cos(math.pi/32)
        return np.array([[radius*math.cos(a),radius*math.sin(a),z] for a in np.linspace(0,2*math.pi,32,endpoint=False) for z in [-h,h]])
    return None


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--worlds', type=Path, default=Path('/home/jerry/SmartCar/22round2/src/gazebo/smart_car_description/worlds'))
    parser.add_argument('--output', type=Path, default=Path(__file__).resolve().parents[1]/'maps')
    args = parser.parse_args()
    out = args.output
    out.mkdir(parents=True, exist_ok=True)
    texture = args.worlds/'my_ground_plane/materials/textures/campus_map.png'
    world_file = args.worlds/'map.world'
    original = Image.open(texture).convert('RGB')
    rgb = np.asarray(original.resize((WIDTH,HEIGHT), Image.Resampling.NEAREST if hasattr(Image,'Resampling') else Image.NEAREST)).astype(np.int16)
    r,g,b = rgb.transpose(2,0,1)

    grass_raw = (g>r+8)&(g>b+20)&(g>65)
    # Fill only small enclosed gaps; never fill all holes in the exterior green ring.
    holes = binary_fill_holes(grass_raw)&~grass_raw
    labels,n = label(holes)
    areas = np.bincount(labels.ravel())*RES**2
    grass = grass_raw | np.isin(labels,[k for k in range(1,n+1) if areas[k]<=5.0])
    blue = (b>r+25)&(b>g+5)
    labels,n = label(blue)
    lakes = np.zeros_like(blue)
    lake_records=[]
    for name,point in [('central_lake',(3.0,2.0)),('southeast_lake',(19.0,-15.0))]:
        row,col=index(*point); component=int(labels[row,col])
        if not component:
            raise RuntimeError(f'{name} seed is not in blue water; review texture alignment')
        area = binary_fill_holes(labels==component)
        lakes |= area
        lake_records.append({'name':name,'seed_world':point,'area_m2':round(float(area.sum()*RES**2),3)})

    football=polygon_mask([(-21.25,6.65),(-10.25,6.65),(-10.25,13.95),(-21.25,13.95)])
    # Conservative strategy: keep the entire track out of candidate routes.
    # This is a policy choice, not a claim that the rules explicitly ban the track.
    left,right,cy,radius=-21.1,-10.9,10.25,5.0
    stadium_points=[(left+radius*math.cos(a),cy+radius*math.sin(a)) for a in np.linspace(math.pi/2,3*math.pi/2,81)]
    stadium_points += [(right+radius*math.cos(a),cy+radius*math.sin(a)) for a in np.linspace(-math.pi/2,math.pi/2,81)]
    track_policy=polygon_mask(stadium_points)

    # Known painted facade/entrance decorations; these are not grass.
    # Clearing semantic paint never clears physical wall collisions below.
    facade = polygon_mask([(14.9,-0.25),(18.3,-0.25),(18.3,1.15),(14.9,1.15)])
    grass &= ~facade
    forbidden = grass | lakes | football | track_policy

    # Positive, deliberately simple whitelist: asphalt, neutral paving/floors,
    # warehouse purple floor. Unclassified paint remains unknown, not free.
    spread=np.max(rgb,axis=2)-np.min(rgb,axis=2)
    asphalt=(np.max(rgb,axis=2)<65)
    paving=(spread<28)&(np.min(rgb,axis=2)>80)
    rows,cols=np.indices((HEIGHT,WIDTH))
    xs=ORIGIN[0]+(cols+.5)*RES; ys=20-(rows+.5)*RES
    warehouse=(xs>-26)&(xs<-6)&(ys>-17)&(ys<0)&(b>g+8)&(r>g+2)&(r>160)&(b>170)
    legal=(asphalt|paving|warehouse|facade)&~forbidden

    world=ET.parse(world_file).getroot().find('world')
    states = world.findall('state')
    saved_models = {m.get('name'): m for m in states[-1].findall('model')} if states else {}
    pose_audit = {}
    def effective_pose(name, definition):
        saved = saved_models.get(name)
        # Saved model poses are absolute: replace, never add to the definition.
        matrix = transform(saved) if saved is not None else definition
        pose_audit[name] = {'source': 'state/model' if saved is not None else 'definition',
                            'world_matrix': matrix.tolist()}
        return matrix

    geometry=np.zeros_like(forbidden)
    transient=np.zeros_like(forbidden)
    report={'collision_shapes_projected':0,'overhead_shapes_skipped':0,'unsupported_shapes':[],'dynamic_models_omitted':[],'temporary_objects_omitted_from_pgm':[]}
    z_low,z_high=.01,.30
    def project(model,parent,instance,temporary=False,world_pose=None):
        nonlocal geometry,transient
        mt=parent@transform(model) if world_pose is None else world_pose
        for link in model.findall('link'):
            lt=mt@transform(link)
            for collision in link.findall('collision'):
                shape=collision.find('geometry')
                if shape.find('plane') is not None: continue
                vertices=shape_vertices(shape)
                if vertices is None:
                    report['unsupported_shapes'].append(instance+'/'+link.get('name',''));continue
                matrix=lt@transform(collision)
                v=(matrix@np.c_[vertices,np.ones(len(vertices))].T).T[:,:3]
                if v[:,2].min()>z_high or v[:,2].max()<z_low:
                    report['overhead_shapes_skipped']+=1;continue
                hull=ConvexHull(v[:,:2])
                raster=polygon_mask(v[hull.vertices,:2])
                if temporary:transient|=raster
                else:geometry|=raster
                report['collision_shapes_projected']+=1
        for nested in model.findall('model'):
            project(nested,mt,instance+'/'+nested.get('name',''),temporary)

    for model in world.findall('model'):
        name=model.get('name','')
        if name.startswith('pedestrian_'):
            report['dynamic_models_omitted'].append(name);continue
        root_pose = effective_pose(name,transform(model))
        if name == 'my_ground_plane' and not np.allclose(root_pose,np.eye(4)):
            raise RuntimeError('Ground moved: texture projection must be updated')
        project(model,np.eye(4),name,world_pose=root_pose)
    source_models={}
    for include in world.findall('include'):
        uri=include.findtext('uri');name=include.findtext('name') or uri
        folder=uri.removeprefix('model://');path=args.worlds/folder/'model.sdf'
        if not path.is_file():
            report['unsupported_shapes'].append(uri);continue
        temporary=folder.startswith('road_hazard_') or folder=='traffic_cone'
        if temporary:report['temporary_objects_omitted_from_pgm'].append(name)
        source_models[str(path.relative_to(args.worlds))]=hashlib.sha256(path.read_bytes()).hexdigest()
        included = ET.parse(path).getroot().find('model')
        root_pose = effective_pose(name,transform(include)@transform(included))
        if folder == 'my_ground_plane' and not np.allclose(root_pose,np.eye(4)):
            raise RuntimeError('Ground moved: texture projection must be updated')
        project(included,np.eye(4),name,temporary,world_pose=root_pose)

    semantic=np.where(forbidden,0,254).astype('uint8')
    occupancy=np.full((HEIGHT,WIDTH),205,dtype='uint8')
    occupancy[legal]=254
    occupancy[forbidden|geometry]=0
    Image.fromarray(occupancy).save(out/'fitted_traversability_demo.png')
    for stem,arr in [('semantic_keepout_demo',semantic),('fitted_traversability_demo',occupancy)]:
        Image.fromarray(arr).save(out/(stem+'.pgm'))
        (out/(stem+'.yaml')).write_text(f'image: {stem}.pgm\nmode: trinary\nresolution: 0.05\norigin: [-30.0, -20.0, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
    # Review assertions refer to actual intended regions, not task outcomes.
    for point in [(3,2),(19,-15),(-15.7,10.2)]:
        assert occupancy[index(*point)]==0,point
    assert occupancy[index(-6,-13)]==254, 'Base not provisionally free: review fit'
    door = np.array(pose_audit['sc_world']['world_matrix']) @ np.array([17.85674,-.068442,0,1])
    assert occupancy[index(*door[:2])]==254, 'State-aligned C door opening was blocked'
    for dx in [-.6,.6]:
        wall = np.array(pose_audit['sc_world']['world_matrix']) @ np.array([17.85674+dx,-.068442,0,1])
        assert geometry[index(*wall[:2])], 'C door side wall missing'
    report['c_door_world_xy'] = door[:2].tolist()
    report['root_model_poses'] = pose_audit
    assert set(np.unique(occupancy)).issubset({0,205,254})

    report.update({'kind':'OFFLINE FITTED SCHEMATIC; NOT SLAM; NOT VALIDATED FOR NAVIGATION',
        'resolution':RES,'size':[WIDTH,HEIGHT],'origin':list(ORIGIN),'texture_size':original.size,
        'geometry_pose_source':'last world/state model pose overrides root definition; local link/collision definitions retained',
        'state_sc_world_pose':world.findtext("state/model[@name='sc_world']/pose"),
        'projection_height_band_m':[z_low,z_high],'lakes':lake_records,
        'track_policy':'Conservatively forbidden; exact rule needs confirmation',
        'free_m2':round(float((occupancy==254).sum()*RES**2),3),'unknown_m2':round(float((occupancy==205).sum()*RES**2),3),
        'blocked_m2':round(float((occupancy==0).sum()*RES**2),3),
        'source_sha256':{'map.world':hashlib.sha256(world_file.read_bytes()).hexdigest(),'campus_map.png':hashlib.sha256(texture.read_bytes()).hexdigest(),**source_models}})
    (out/'semantic_demo_audit.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))

    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Patch
    colors=np.zeros((HEIGHT,WIDTH,3),dtype='uint8')
    colors[:]=[190,190,190];colors[legal]=[245,245,245]
    colors[grass]=[86,146,74];colors[lakes]=[60,150,205]
    colors[football|track_policy]=[182,119,191];colors[geometry]=[25,25,25]
    fig,axes=plt.subplots(1,2,figsize=(15,6))
    axes[0].imshow(rgb.astype('uint8'),extent=(-30,30,-20,20))
    overlay=np.zeros((HEIGHT,WIDTH,4));overlay[forbidden]=[.8,.05,.6,.45];overlay[geometry]=[1,.1,.05,.85]
    axes[0].imshow(overlay,extent=(-30,30,-20,20));axes[0].set_title('Current texture + fitted no-go + STATE-aligned collisions')
    axes[1].imshow(colors,extent=(-30,30,-20,20));axes[1].set_title('Fitted traversability: schematic only')
    for ax in axes:
        ax.set_xlabel('world x (m)');ax.set_ylabel('world y (m)');ax.plot(-6,-13,'r*',markersize=8)
    axes[1].legend(handles=[Patch(color=np.array(c)/255,label=l) for c,l in [([245,245,245],'Candidate free'),([25,25,25],'Static collision'),([86,146,74],'Grass'),([60,150,205],'Both lakes'),([182,119,191],'Sports area (track: policy)'),([190,190,190],'Unreviewed')]],fontsize=7,loc='upper left',bbox_to_anchor=(1.01,1))
    fig.suptitle('0.05 m/cell | no SLAM | saved model STATE applied | no robot-footprint inflation',fontsize=10)
    fig.tight_layout();fig.savefig(out/'fitted_traversability_preview.png',dpi=160,bbox_inches='tight');plt.close(fig)
    print(json.dumps({k:report[k] for k in ['lakes','free_m2','unknown_m2','blocked_m2','collision_shapes_projected','overhead_shapes_skipped','unsupported_shapes']},ensure_ascii=False,indent=2))


if __name__=='__main__': main()
