"""离线生成城市外观资源；主建筑碰撞、航迹和传感器数据不变。"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[2]
ASSETS = ROOT/'simulation/models/city_assets'


def tag(parent, element_name, text=None, **attributes):
    child = ET.SubElement(parent, element_name, **attributes)
    if text is not None: child.text = str(text)
    return child


class Mesh:
    def __init__(self):
        self.positions, self.normals, self.uvs, self.triangles = [], [], [], []

    def triangle(self, points, uvs=None, normals=None):
        points = np.asarray(points, dtype=float)
        if normals is None:
            normal = np.cross(points[1]-points[0], points[2]-points[0])
            length = np.linalg.norm(normal)
            if length < 1e-12: return
            normals = np.tile(normal/length, (3, 1))
        index = len(self.positions)
        self.positions.extend(points); self.normals.extend(normals)
        self.uvs.extend(uvs if uvs is not None else [[0, 0], [1, 0], [1, 1]])
        self.triangles.extend([index, index+1, index+2])

    def quad(self, points, uvs=None):
        uv = np.asarray(uvs if uvs is not None else [[0, 0], [1, 0], [1, 1], [0, 1]])
        points = np.asarray(points)
        for indices in [[0, 1, 2], [0, 2, 3]]:
            self.triangle(points[indices], uv[indices])

    def box(self, center, size, yaw=0):
        sx, sy, sz = np.array(size)/2
        local = np.array([[-sx,-sy,-sz],[sx,-sy,-sz],[sx,sy,-sz],[-sx,sy,-sz],
                          [-sx,-sy,sz],[sx,-sy,sz],[sx,sy,sz],[-sx,sy,sz]])
        c, s = math.cos(yaw), math.sin(yaw)
        rotation = np.array([[c,-s,0],[s,c,0],[0,0,1]])
        points = local@rotation.T+center
        for indices in [[0,1,5,4],[1,2,6,5],[2,3,7,6],[3,0,4,7],[4,5,6,7],[3,2,1,0]]:
            self.quad(points[indices])

    def cylinder(self, first, second, radius, segments=10):
        first, second = np.array(first,dtype=float), np.array(second,dtype=float)
        axis = second-first; axis /= np.linalg.norm(axis)
        ref = np.array([1.,0,0]) if abs(axis[0]) < .8 else np.array([0.,1,0])
        side = np.cross(axis,ref); side /= np.linalg.norm(side)
        up = np.cross(axis,side)
        ring = [radius*(math.cos(t)*side+math.sin(t)*up) for t in np.linspace(0,2*np.pi,segments,endpoint=False)]
        for i in range(segments):
            a, b = ring[i], ring[(i+1)%segments]
            self.quad([first+a,first+b,second+b,second+a])
            self.triangle([first,first+b,first+a]); self.triangle([second,second+a,second+b])

    def ellipsoid(self, center, radii):
        center, radii = np.array(center), np.array(radii)
        for j in range(6):
            for i in range(10):
                pts = []
                for lat, lon in [(j,i),(j,i+1),(j+1,i+1),(j+1,i)]:
                    t, p = np.pi*lat/6, 2*np.pi*lon/10
                    pts.append(center+radii*np.array([math.sin(t)*math.cos(p),math.sin(t)*math.sin(p),math.cos(t)]))
                self.quad(pts[::-1])

    def save(self, name):
        path = ASSETS/'meshes'/f'{name}.dae'
        # Unprefixed COLLADA XML keeps independent SDF parsing namespaces clean.
        root = ET.Element('COLLADA', xmlns='http://www.collada.org/2005/11/COLLADASchema', version='1.4.1')
        asset = tag(root, 'asset'); tag(asset,'unit', name='meter', meter='1'); tag(asset,'up_axis','Z_UP')
        effect = tag(tag(root,'library_effects'),'effect',id='surface_fx')
        lambert = tag(tag(tag(effect,'profile_COMMON'),'technique',sid='common'),'lambert')
        tag(tag(lambert,'diffuse'),'color','1 1 1 1')
        material = tag(tag(root,'library_materials'),'material',id='surface_mat')
        tag(material,'instance_effect',url='#surface_fx')
        geometry = tag(tag(root,'library_geometries'),'geometry',id='geometry',name=name)
        mesh = tag(geometry,'mesh')
        for id_, values, columns in [('positions',self.positions,['X','Y','Z']),
                                      ('normals',self.normals,['X','Y','Z']),('uvs',self.uvs,['S','T'])]:
            array = np.array(values)
            source = tag(mesh,'source',id=id_)
            tag(source,'float_array',' '.join(f'{x:.7f}' for x in array.ravel()),id=id_+'-array',count=str(array.size))
            accessor = tag(tag(source,'technique_common'),'accessor',source='#'+id_+'-array',count=str(len(array)),stride=str(len(columns)))
            for col in columns:tag(accessor,'param',name=col,type='float')
        vertices = tag(mesh,'vertices',id='vertices'); tag(vertices,'input',semantic='POSITION',source='#positions')
        triangles = tag(mesh,'triangles',count=str(len(self.triangles)//3),material='surface')
        tag(triangles,'input',semantic='VERTEX',source='#vertices',offset='0')
        tag(triangles,'input',semantic='NORMAL',source='#normals',offset='1')
        tag(triangles,'input',semantic='TEXCOORD',source='#uvs',offset='2',set='0')
        tag(triangles,'p',' '.join(f'{i} {i} {i}' for i in self.triangles))
        scene = tag(tag(root,'library_visual_scenes'),'visual_scene',id='scene')
        instance = tag(tag(scene,'node',id='node'),'instance_geometry',url='#geometry')
        tag(tag(tag(instance,'bind_material'),'technique_common'),'instance_material',symbol='surface',target='#surface_mat')
        tag(tag(root,'scene'),'instance_visual_scene',url='#scene')
        ET.ElementTree(root).write(path,encoding='utf-8',xml_declaration=True)
        return f'model://city_assets/meshes/{name}.dae'


def static_model(world, name, pose=None):
    model = tag(world,'model',name=name); tag(model,'static','true')
    if pose is not None: tag(model,'pose',' '.join(map(str,pose)))
    return model, tag(model,'link',name='link')


def visual(link, name, uri, color, texture=None, emissive=False):
    v = tag(link,'visual',name=name)
    tag(tag(tag(v,'geometry'),'mesh'),'uri',uri)
    material = tag(v,'material')
    color = ' '.join(map(str,color)) if not isinstance(color,str) else color
    tag(material,'ambient',color); tag(material,'diffuse',color)
    tag(material,'specular','0.08 0.08 0.08 1')
    if emissive:tag(material,'emissive',color)
    if texture:
        metal = tag(tag(material,'pbr'),'metal')
        tag(metal,'albedo_map',texture); tag(metal,'roughness','.8'); tag(metal,'metalness','0')
    return v


def font(size):
    return ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',size)


def texture_uri(name):
    return f'model://city_assets/materials/textures/{name}.png'


def textures(config):
    palettes = [('#b8b4a6','#355364','#7d9199'),('#a8b7c0','#213e50','#608093'),
                ('#b67c60','#30414a','#778b92'),('#d1d2ce','#3f5961','#8ca7b0'),
                ('#6d7d89','#223e50','#5f8194'),('#c5b799','#384e50','#829b9d')]
    for style, (base, glass, reflection) in enumerate(palettes):
        for floors in [12,18]:
            rng = np.random.default_rng(900+style*30+floors)
            image = Image.new('RGB',(1024,1024),base); draw = ImageDraw.Draw(image)
            draw.rectangle((0,0,1023,63),fill='#8d9495')
            for face in range(4):
                start = 256*face; cols = 10 if face < 2 else 7
                cell_x, cell_y = 256/cols, 956/floors
                for row in range(floors):
                    top = 66+row*cell_y
                    draw.line((start,top,start+255,top),fill='#8d9495',width=2)
                    for col in range(cols):
                        left = start+col*cell_x
                        rect = (left+3,top+5,left+cell_x-3,top+cell_y-5)
                        draw.rectangle(rect,fill='#dac99a' if rng.random()<.07 else glass)
                        draw.rectangle((rect[0]+1,rect[1]+1,rect[2]-1,rect[1]+cell_y*.14),fill=reflection)
                        draw.line((rect[0],rect[3],rect[2],rect[1]),fill=reflection,width=1)
                        if style in [1,4]: draw.line((left+cell_x/2,rect[1],left+cell_x/2,rect[3]),fill='#a2aeb3',width=1)
                # Ground-floor shopfront and a darker stone base.
                draw.rectangle((start,977,start+255,1023),fill='#4c555c')
                for col in range(4):
                    left=start+col*64
                    draw.rectangle((left+5,984,left+59,1018),fill=glass)
                    draw.line((left+32,984,left+32,1018),fill='#c6c6bd',width=2)
            image.save(ASSETS/'materials/textures'/f'facade_{style}_{floors}.png')
    for name, accent, title, subtitle in [('start','#16826f','START / PAD A',config['start_pad_label']),
                                          ('finish','#246bc1','FINISH / PAD B',config['finish_pad_label'])]:
        image=Image.new('RGB',(1024,1024),'#b0b4b4'); d=ImageDraw.Draw(image)
        d.rounded_rectangle((24,24,1000,1000),radius=70,fill='#e5e7e3',outline='#ffffff',width=12)
        d.ellipse((112,112,912,912),fill=accent,outline='#ffffff',width=24)
        d.ellipse((158,158,866,866),outline='#ffffff',width=8)
        d.text((512,500),'H',font=font(440),anchor='mm',fill='white',stroke_width=2)
        d.text((512,77),title,font=font(43),anchor='mm',fill='#20323e')
        d.text((512,948),subtitle,font=font(43),anchor='mm',fill='#20323e')
        image.save(ASSETS/'materials/textures'/f'pad_{name}.png')
        board=Image.new('RGB',(1200,360),accent); bd=ImageDraw.Draw(board)
        bd.rounded_rectangle((8,8,1191,351),radius=24,outline='white',width=8)
        bd.text((600,110),title,font=font(106),anchor='mm',fill='white')
        bd.text((600,260),subtitle,font=font(72),anchor='mm',fill='white')
        board.save(ASSETS/'materials/textures'/f'sign_{name}.png')


def building_mesh(size):
    sx,sy,h=np.array(size)/2
    mesh=Mesh()
    faces=[[[sx,sy,-h],[-sx,sy,-h],[-sx,sy,h],[sx,sy,h]],
           [[-sx,-sy,-h],[sx,-sy,-h],[sx,-sy,h],[-sx,-sy,h]],
           [[sx,-sy,-h],[sx,sy,-h],[sx,sy,h],[sx,-sy,h]],
           [[-sx,sy,-h],[-sx,-sy,-h],[-sx,-sy,h],[-sx,sy,h]]]
    for i,points in enumerate(faces):
        u0,u1=(256*i+1)/1024,(256*(i+1)-1)/1024
        mesh.quad(points,[[u0,0],[u1,0],[u1,.9375],[u0,.9375]])
    mesh.quad([[-sx,-sy,h],[sx,-sy,h],[sx,sy,h],[-sx,sy,h]],[[0,.96],[.2,.96],[.2,.99],[0,.99]])
    return mesh


def add_city(world, city, trajectory, show_markers=None):
    from .stage1 import centerline, smooth
    config=json.loads((ROOT/'config/city_visuals.json').read_text())
    for directory in ['meshes','materials/textures']:(ASSETS/directory).mkdir(parents=True,exist_ok=True)
    (ASSETS/'model.config').write_text('<model><name>City scene assets</name><version>1.0</version><sdf version="1.9">model.sdf</sdf></model>')
    (ASSETS/'model.sdf').write_text('<sdf version="1.9"><model name="city_assets"><static>true</static><link name="assets"/></model></sdf>')
    textures(config)
    end=float(trajectory[-1,0]); rng=np.random.default_rng(20261125)
    _,ground=static_model(world,'city_ground')
    c=tag(ground,'collision',name='ground_collision')
    tag(tag(tag(c,'geometry'),'box'),'size',f'{end+250} 520 1')
    tag(c,'pose',f'{end/2} 60 -0.5 0 0 0')
    mesh=Mesh();mesh.box([end/2,60,-.5],[end+250,520,1])
    visual(ground,'urban_ground',mesh.save('ground'),'0.56 0.59 0.56 1')
    primary=[]
    for i,b in enumerate(city):
        _,link=static_model(world,b['name'],[*b['center'],0,0,0])
        collision=tag(link,'collision',name='collision')
        tag(tag(tag(collision,'geometry'),'box'),'size',' '.join(map(str,b['size'])))
        style=(i//2+(i%2)*2)%6; floors=12 if b['size'][2]<49 else 18
        uri=building_mesh(b['size']).save(f'building_{i:03d}')
        visual(link,'facade',uri,'1 1 1 1',texture_uri(f'facade_{style}_{floors}'))
        primary.append(b['name'])
    # Extra city blocks sit behind the original row; the navigation collision
    # model is deliberately limited to the original 58 physical buildings.
    roof=Mesh(); background_count=0
    if config['background_buildings']:
        for i,b in enumerate(city):
            x,y,z=b['center']; side=1 if b['name'].endswith('+1') else -1
            height=float(rng.uniform(22,53)); size=[float(rng.uniform(31,45)),34,height]
            _,link=static_model(world,f'background_block_{i}',[x,float(centerline(x)+side*112),height/2,0,0,0])
            visual(link,'facade',building_mesh(size).save(f'background_{i:03d}'),'1 1 1 1',texture_uri(f'facade_{(i+3)%6}_{12 if height<49 else 18}'))
            background_count+=1
    for b in city:
        x,y,z=b['center']; sx,sy,h=b['size']
        roof.box([x,y,h+.22],[sx+.3,sy+.3,.44])
        roof.box([x+sx*.15,y,h+.9],[6,4,1.2])
        roof.box([x-sx*.2,y+4,h+.65],[3,3,.7])
    _,roof_link=static_model(world,'rooftop_equipment');visual(roof_link,'roofs',roof.save('rooftops'),'0.45 0.49 0.51 1')
    batches={name:Mesh() for name in ['road','sidewalk','curb','white','green','trunk','leaf_light','leaf_dark',
                                    'lamp','lamp_light','car_red','car_blue','car_white','car_gray','glass','tyres']}
    road_width=config['road_width_m']; half=road_width/2
    def narrowing(x):
        return float(smooth((x-430)/100)*(1-smooth((x-720)/100))+
                     smooth((x-1130)/100)*(1-smooth((x-1420)/100)))
    def half_width(x):return half-(half-3.7)*narrowing(x)
    def pavement_width(x):return config['sidewalk_width_m']-(config['sidewalk_width_m']-1.4)*narrowing(x)
    def strip(mesh,x0,x1,low,high,z):
        xs=np.linspace(x0,x1,max(2,int((x1-x0)/3)+1))
        for a,b in zip(xs[:-1],xs[1:]):
            la,lb=low(a) if callable(low) else low,low(b) if callable(low) else low
            ha,hb=high(a) if callable(high) else high,high(b) if callable(high) else high
            mesh.quad([[a,float(centerline(a))+la,z],[b,float(centerline(b))+lb,z],
                       [b,float(centerline(b))+hb,z],[a,float(centerline(a))+ha,z]])
    strip(batches['road'],-100,end+100,lambda x:-half_width(x),half_width,.025)
    for side in [-1,1]:
        outer=lambda x,s=side:s*(half_width(x)+pavement_width(x)+.15)
        inner=lambda x,s=side:s*(half_width(x)+.15)
        low,high=(inner,outer) if side>0 else (outer,inner)
        strip(batches['sidewalk'],-100,end+100,low,high,.08)
        inner=lambda x,s=side:s*(half_width(x)+.02)
        outer=lambda x,s=side:s*(half_width(x)+.18)
        lo,hi=(inner,outer) if side>0 else (outer,inner)
        strip(batches['curb'],-100,end+100,lo,hi,.16)
        inner=lambda x,s=side:s*(half_width(x)+pavement_width(x)+.3)
        outer=lambda x,s=side:s*23.5
        lo,hi=(inner,outer) if side>0 else (outer,inner)
        strip(batches['green'],35,end-35,lo,hi,.027)
        strip(batches['white'],30,end-28,lambda x,s=side:s*(half_width(x)-.35)-.06,
              lambda x,s=side:s*(half_width(x)-.35)+.06,.032)
    crossroads=np.arange(97.5,end,260)
    for x in crossroads:
        y=float(centerline(x));batches['road'].box([x,y,.015],[18,310,.02])
        for dx in [-12,12]:
            local_half=half_width(x+dx)
            for dy in np.arange(-local_half+.5,local_half,1.1):
                batches['white'].box([x+dx,float(centerline(x+dx))+dy,.038],[3,.55,.012])
        for sign in [-1,1]:
            for yy in np.arange(22,150,10):
                batches['white'].box([x,y+sign*yy,.033],[.14,4,.01])
    for x in np.arange(32,end-28,10):
        if any(abs(x-cross)<20 for cross in crossroads):continue
        strip(batches['white'],x,x+4,-.065,.065,.034)
    # Street furniture is visual and outside the route's central flight corridor.
    for i,x in enumerate(np.arange(45,end-25,65)):
        yaw=math.atan2(float(centerline(x+.1)-centerline(x-.1)),.2)
        y=float(centerline(x))
        for side in [-1,1]:
            py=y+side*(half_width(x)+pavement_width(x)*.6)
            batches['lamp'].cylinder([x,py,0],[x,py,8],.10)
            batches['lamp'].cylinder([x,py,7.9],[x,py-side*2.1,8.25],.08)
            batches['lamp'].box([x,py-side*2.1,8.22],[1.1,.45,.15])
            batches['lamp_light'].box([x,py-side*2.1,8.13],[.85,.3,.035])
            tx=x+13;ty=float(centerline(tx))+side*(half_width(tx)+pavement_width(tx)+2.5)
            free_tree=not any(abs(tx-b['center'][0])<b['size'][0]/2+2 and
                              abs(ty-b['center'][1])<b['size'][1]/2+2 for b in city)
            if config['street_trees'] and free_tree:
                batches['trunk'].cylinder([tx,ty,0],[tx,ty,3.9],.18,8)
                leaf='leaf_light' if (i+side)%2 else 'leaf_dark'
                batches[leaf].ellipsoid([tx,ty,4.4],[1.55,1.5,1.9])
                batches[leaf].ellipsoid([tx+.8,ty-.3,4.0],[1.05,1.1,1.35])
            if config['parked_cars'] and (i+side)%2==0 and half_width(x)>8:
                cx,cy=x-9,y+side*(half_width(x)-2.3)
                color=['car_red','car_blue','car_white','car_gray'][i%4]
                def carpoint(local):
                    a,b,z=local;return np.array([cx+math.cos(yaw)*a-math.sin(yaw)*b,cy+math.sin(yaw)*a+math.cos(yaw)*b,z])
                batches[color].box(carpoint([0,0,.65]),[4.35,1.85,.65],yaw)
                batches['glass'].box(carpoint([-.2,0,1.16]),[2.35,1.65,.62],yaw)
                batches[color].box(carpoint([-.25,0,1.49]),[2.3,1.68,.08],yaw)
                for wx in [-1.4,1.4]:
                    for wy in [-.94,.94]:
                        batches['tyres'].cylinder(carpoint([wx,wy-.12,.39]),carpoint([wx,wy+.12,.39]),.36,10)
                for wy in [-.64,.64]:
                    batches['lamp_light'].box(carpoint([2.19,wy,.79]),[.04,.36,.16],yaw)
    colors={'road':'0.16 0.18 0.20 1','sidewalk':'0.68 0.68 0.64 1','curb':'0.82 0.82 0.77 1',
            'white':'0.94 0.95 0.91 1','green':'0.29 0.43 0.28 1','trunk':'0.31 0.23 0.17 1',
            'leaf_light':'0.30 0.47 0.23 1','leaf_dark':'0.18 0.35 0.23 1',
            'lamp':'0.27 0.32 0.35 1','lamp_light':'0.88 0.93 0.90 1',
            'car_red':'0.55 0.20 0.16 1','car_blue':'0.17 0.32 0.46 1',
            'car_white':'0.84 0.85 0.81 1','car_gray':'0.34 0.37 0.4 1',
            'glass':'0.16 0.25 0.30 1','tyres':'0.07 0.08 0.09 1'}
    _,street=static_model(world,'city_streets_and_furniture')
    for name,mesh in batches.items():
        if mesh.positions:visual(street,name,mesh.save(name),colors[name],emissive=name=='lamp_light')
    pads=[]
    for name,point in [('start',trajectory[0]),('finish',trajectory[-1])]:
        x,y=point[:2]
        _,link=static_model(world,f'{name}_landing_platform')
        base=Mesh();base.box([x,y,-.10],[24,24,.20])
        visual(link,'concrete_platform',base.save(f'pad_base_{name}'),'0.72 0.75 0.74 1')
        collision=tag(link,'collision',name='platform_ground_contact')
        tag(collision,'pose',f'{x} {y} -0.10 0 0 0')
        tag(tag(tag(collision,'geometry'),'box'),'size','24 24 .20')
        deck=Mesh();deck.quad([[x-9,y-9,.035],[x+9,y-9,.035],[x+9,y+9,.035],[x-9,y+9,.035]])
        visual(link,'marked_deck',deck.save(f'pad_deck_{name}'),'1 1 1 1',texture_uri(f'pad_{name}'))
        frame=Mesh();lights=Mesh()
        for dx in [-10.5,10.5]:
            for dy in [-10.5,10.5]:
                frame.cylinder([x+dx,y+dy,0],[x+dx,y+dy,.25],.16)
                lights.cylinder([x+dx,y+dy,.25],[x+dx,y+dy,.38],.13)
        for dx in [-3,3]:frame.cylinder([x+dx,y+12,0],[x+dx,y+12,3.8],.10)
        frame.box([x,y+12,4.15],[8.5,.22,2.7])
        visual(link,'sign_frame',frame.save(f'pad_frame_{name}'),'0.26 0.32 0.36 1')
        visual(link,'pad_beacons',lights.save(f'pad_lights_{name}'),'0.12 0.8 0.55 1' if name=='start' else '0.15 0.48 0.95 1',emissive=True)
        board=Mesh();board.quad([[x-4.2,y+11.87,2.85],[x+4.2,y+11.87,2.85],
                                [x+4.2,y+11.87,5.45],[x-4.2,y+11.87,5.45]])
        visual(link,'bilingual_sign',board.save(f'pad_sign_{name}'),'1 1 1 1',texture_uri(f'sign_{name}'))
        pads.append({'name':name,'center_enu_m':[float(x),float(y),0.], 'contact_surface_height_m':0.})
    if show_markers is None:show_markers=config['show_route_markers']
    if show_markers:
        marker=Mesh()
        for point in trajectory[::500]:marker.box(point,[.25,.25,.1])
        _,link=static_model(world,'debug_truth_route_markers')
        visual(link,'debug_markers',marker.save('debug_route_markers'),'1 .6 .05 1')
    summary={'primary_physical_buildings':len(primary),'background_visual_buildings':background_count,
             'route_markers_visible':bool(show_markers),'landing_platforms':pads,
             'decorative_furniture_has_collision':False,
             'assets':'local procedural textures and meshes; no network/Fuel required',
             'benchmark_data_modified':False}
    out=ROOT/'outputs/city_scene';out.mkdir(parents=True,exist_ok=True)
    (out/'scene_summary.json').write_text(json.dumps(summary,indent=2))
    (ASSETS/'README.txt').write_text('Procedural city textures and COLLADA meshes generated by src/usv_navigation/city_scene.py. No external image assets. Main physical building footprints follow outputs/step1/buildings.json. Street furniture and distant blocks are decorative visuals.\n')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--show-route-markers',action='store_true',default=None)
    args=parser.parse_args()
    from .stage1 import write_world
    from .px4_world import generate
    city=json.loads((ROOT/'outputs/step1/buildings.json').read_text())
    with np.load(ROOT/'outputs/step1/truth.npz') as data:p=data['position_enu_m']
    before={str(f.relative_to(ROOT)):hashlib.sha256(f.read_bytes()).hexdigest()
            for f in [ROOT/'outputs/step1/truth.npz',ROOT/'outputs/step1/buildings.json']}
    write_world(city,p,show_route_markers=args.show_route_markers)
    generate()
    assert all(hashlib.sha256((ROOT/name).read_bytes()).hexdigest()==digest for name,digest in before.items())
    print((ROOT/'outputs/city_scene/scene_summary.json').read_text())


if __name__=='__main__':main()
