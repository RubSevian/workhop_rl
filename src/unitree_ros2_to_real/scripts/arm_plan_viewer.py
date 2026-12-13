#!/usr/bin/env python3
## @file arm_plan_viewer.py
# @brief Read-only, cached URDF stick model and planning snapshot renderer.
"""Read-only, cached URDF stick model and planning snapshot renderer."""
from functools import lru_cache
import json
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation


## @brief Read the fixed/joint URDF chain used by the read-only arm plan renderer.
# @param path Input/output file or resource path explicitly selected by the caller.
# @return The result produced by `tuple` after the preceding validation/projection steps.
# @throws ValueError when `Invalid URDF chain`.
@lru_cache(maxsize=4)
def arm_chain(path):
    joints = ET.parse(path).getroot().findall('joint')
    parents = {j.find('child').get('link'): j for j in joints}
    chain = []; link = 'End_link'
    while link != 'base_link':
        j = parents[link]; origin = j.find('origin'); axis = j.find('axis')
        xyz = np.fromstring(origin.get('xyz','0 0 0') if origin is not None else '0 0 0',sep=' ')
        rpy = np.fromstring(origin.get('rpy','0 0 0') if origin is not None else '0 0 0',sep=' ')
        vector = np.fromstring(axis.get('xyz','1 0 0') if axis is not None else '1 0 0',sep=' ')
        chain.append((j.get('name'),j.get('type'),xyz,rpy,vector))
        link = j.find('parent').get('link')
        if len(chain)>100:raise ValueError('Invalid URDF chain')
    return tuple(reversed(chain))


## @brief Evaluate the saved URDF arm chain at the supplied joint configuration.
# @param path Input/output file or resource path explicitly selected by the caller.
# @param q Measured or candidate joint-angle vector in radians.
# @return Tuple of `np.array(points)`, `t`.
# @throws ValueError when `Invalid arm joints`.
# @throws ValueError when `Unsupported arm joint`.
def arm_fk(path,q):
    q=np.asarray(q,dtype=float)
    if q.shape!=(6,) or not np.isfinite(q).all():raise ValueError('Invalid arm joints')
    angles={f'joint{i+1}':q[i] for i in range(6)}
    t=np.eye(4);points=[np.zeros(3)]
    for name,kind,xyz,rpy,axis in arm_chain(str(path)):
        origin=np.eye(4);origin[:3,3]=xyz;origin[:3,:3]=Rotation.from_euler('xyz',rpy).as_matrix()
        t=t@origin
        if kind!='fixed':
            points.append(t[:3,3].copy())
            if kind not in ('revolute','continuous'):raise ValueError('Unsupported arm joint')
            turn=np.eye(4);turn[:3,:3]=Rotation.from_rotvec(axis/np.linalg.norm(axis)*angles[name]).as_matrix()
            t=t@turn
    points.append(t[:3,3].copy())
    return np.array(points),t


## @brief Build the homogeneous transform for the supplied position/orientation representation.
# @param pose Position/orientation representation in the coordinate frame required by the surrounding
#   geometry API.
# @return The computed or retained `t` value.
def pose_matrix(pose):
    t=np.eye(4);t[:3,3]=pose[:3];t[:3,:3]=Rotation.from_euler('xyz',pose[3:]).as_matrix()
    return t


## @brief Decode an arm-plan JSON snapshot and reject display frames other than base_link.
# @param path Input/output file or resource path explicitly selected by the caller.
# @return Decoded JSON snapshot whose display frame is base_link.
# @throws ValueError when `Unsupported display frame`.
def load_arm_snapshot(path):
    data=json.loads(path.read_text())
    if data.get('frame')!='base_link':raise ValueError('Unsupported display frame')
    return data


## @brief Draw measured, planned and candidate arm geometry from a saved planning snapshot.
# @param ax Matplotlib axes receiving diagnostic geometry artists.
# @param data Status/measurement mapping accepted by the surrounding adapter. Reads `camera_to_arm`, `get`,
#   `current_q`, `candidates`, `ik`, `urdf`.
# @param candidate_name Saved candidate identifier selecting the corresponding plan/geometry snapshot.
# @param snapshot Saved measured/planning snapshot; this reader does not acquire a new hardware sample.
# @param top Whether the read-only plot uses its configured top-view projection.
def draw_arm_snapshot(ax,data,candidate_name,*,snapshot=None,top=False):
    view=(ax.elev,ax.azim);ax.clear();extent=[]
    ## @brief Draw one forward-kinematics arm polyline with the selected diagnostic style.
    # @param q Measured or candidate joint-angle vector in radians.
    # @param color RGB image, or rendering colour when used by a plotting helper.
    # @param label Human-readable diagnostic legend or geometry label.
    # @param style Matplotlib line style used only by the saved-data arm renderer.
    # @return The computed or retained `t` value.
    def arm(q,color,label,style='-'):
        pts,t=arm_fk(data['urdf'],q);extent.extend(pts)
        ax.plot(*pts.T,linestyle=style,marker='o',ms=3,lw=2,color=color,label=label)
        return t
    if snapshot is not None:
        from grasp_viewer import matched_arm,snapshot_cloud
        if matched_arm(snapshot,data) is not None:
            xyz,rgb,mask=snapshot_cloud(snapshot,step=6)
            camera=np.asarray(data['camera_to_arm'])
            xyz=xyz@camera[:3,:3].T+camera[:3,3]
            # Show target geometry only here; full surroundings are in the cloud tab.
            if mask.any():
                ax.scatter(*xyz[mask].T,c=rgb[mask],s=3,alpha=.5,label='Measured target surface')
                extent.extend(xyz[mask])
    center=data.get('target_center')
    if center and center.get('active'):
        point=np.asarray(center['center_base_m']);extent.append(point)
        ax.scatter(*point,c='magenta',marker='x',s=80,label='Visible target centre')
    arm(data['current_q'],'gray','Measured at planning start')
    ax.scatter(0,0,0,c='black',s=55,label='Arm base / robot marker')
    candidate=next((c for c in data['candidates'] if c['candidate']==candidate_name),None)
    if candidate is not None:
        pre=pose_matrix(candidate['pregrasp_End_link_pose6d'])
        target=pose_matrix(candidate['grasp_End_link_pose6d'])
        camera=np.asarray(data['camera_to_arm'])
        obj=(camera@np.r_[candidate['translation_camera_m'],1])[:3]
        ax.scatter(*obj,c='orange',s=80,label='GraspNet origin (not object centre)')
        extent.extend([pre[:3,3],target[:3,3],obj])
        ax.plot(*np.array([pre[:3,3],target[:3,3]]).T,'k--',label=f'Approach {np.linalg.norm(pre[:3,3]-target[:3,3])*100:.1f} cm')
        ax.scatter(*target[:3,3],c='red',marker='x',s=50,label='Requested TCP')
        ax.quiver(*target[:3,3],*(target[:3,0]*.06),color='red',label='Requested local +X')
        # Symbolic jaws are drawn in the recorded GraspNet convention.
        rotation=camera[:3,:3]@np.asarray(candidate['rotation_camera'])
        width=candidate['width_m'];depth=candidate['depth_m']
        jaws=np.array([[depth,width/2,0],[-.04,width/2,0],[-.04,-width/2,0],[depth,-width/2,0]])@rotation.T+obj
        ax.plot(*jaws.T,color='red',lw=2,label='Requested gripper (schematic)')
        calls=[c for c in data['ik'] if c.get('candidate')==candidate_name]
        for stage,color in [('pregrasp','royalblue'),('approach','seagreen'),('retreat','purple')]:
            valid=[c for c in calls if c.get('stage')==stage and c.get('success')]
            if valid:arm(valid[-1]['joints'],color,stage+' IK (not execution)')
        failed=[c for c in calls if not c.get('success') and 'joints' in c]
        if failed and np.isfinite(failed[-1]['joints']).all():
            arm(failed[-1]['joints'],'crimson','FAILED IK — not executable',':')
        path=[arm_fk(data['urdf'],c['joints'])[1][:3,3] for c in calls
              if c.get('stage')=='approach' and c.get('success')]
        if path:ax.plot(*np.array(path).T,color='seagreen',lw=1,label='Accepted approach TCP samples')
    pts=np.array(extent);center=(pts.min(0)+pts.max(0))/2;r=max(np.ptp(pts,axis=0).max()*.6,.15)
    for setter,c in zip((ax.set_xlim,ax.set_ylim,ax.set_zlim),center):setter(c-r,c+r)
    ax.set_box_aspect((1,1,1));ax.view_init(90,-90) if top else ax.view_init(*view)
    ax.set(xlabel='base_link X (m)',ylabel='Y (m)',zlabel='Z (m)')
    selected=data.get('selected')==candidate_name and candidate is not None
    ax.set_title(f'{candidate_name or "Waiting for candidates"}\n'+
                 ('SELECTED; configured collision checks passed' if selected else 'Diagnostic only; candidate not approved'))
    ax.legend(fontsize=7,loc='upper left')


## @brief Object and depth in arm base, without rotating the object into jaw axes.
# @param ax Matplotlib axes receiving diagnostic geometry artists.
# @param data Status/measurement mapping accepted by the surrounding adapter. Reads `candidates`,
#   `camera_to_arm`, `get`.
# @param candidate_name Saved candidate identifier selecting the corresponding plan/geometry snapshot.
# @param snapshot Saved measured/planning snapshot; this reader does not acquire a new hardware sample.
# @param top Whether the read-only plot uses its configured top-view projection.
def draw_depth_snapshot(ax,data,candidate_name,*,snapshot=None,top=False):
    """Object and depth in arm base, without rotating the object into jaw axes."""
    from grasp_viewer import matched_arm,snapshot_cloud
    ax.clear()
    c=next((c for c in data['candidates'] if c['candidate']==candidate_name),None)
    if c is None:
        ax.set_title('Waiting for a candidate');return
    camera=np.asarray(data['camera_to_arm']);rotation=camera[:3,:3]@np.asarray(c['rotation_camera'])
    origin=camera[:3,:3]@np.asarray(c['translation_camera_m'])+camera[:3,3]
    ## @brief Transform saved depth points into the selected arm-base display coordinates.
    # @param points Ordered trajectory or geometry samples used by the stated checker.
    # @return The computed or retained `np.asarray(points) @ rotation.T + origin` value.
    def base(points):return np.asarray(points)@rotation.T+origin
    depth=float(c['depth_m']);width=float(c['width_m'])
    paired=snapshot is not None and matched_arm(snapshot,data) is not None
    geometry=snapshot['metadata'].get('parameters',{}).get('cloud_collision',{}) if paired else {}
    length=float(geometry.get('finger_length_m',.08));extent=[origin]
    if paired:
        xyz,rgb,mask=snapshot_cloud(snapshot,step=3)
        xyz=xyz@camera[:3,:3].T+camera[:3,3]
        if mask.any():
            target=xyz[mask];extent.extend(target)
            ax.scatter(*target.T,c=rgb[mask],s=5,alpha=.55,label='Measured target surface')
    for y in [-width/2,width/2]:
        points=base([[depth-length,y,0],[depth,y,0]]);extent.extend(points)
        ax.plot(*points.T,c='red',lw=3,label='Usable jaws (schematic)' if y<0 else None)
    tips=base([[depth,-width/2,0],[depth,width/2,0]])
    ax.plot(*tips.T,c='red',ls='--',label='Jaw tip plane')
    end=base([depth,0,0]);arrow=end-origin
    ax.quiver(*origin,*arrow,color='blue',linewidth=2.5,arrow_length_ratio=.2)
    ax.plot(*np.array([origin,end]).T,c='blue',lw=2,label=f'GraspNet depth: {depth*1000:.0f} mm')
    ax.text(*(origin+arrow/2+np.array([0,0,.015])),f'{depth*1000:.0f} mm',color='blue')
    ax.scatter(*origin,c='orange',s=35,label='Depth origin')
    center=data.get('target_center')
    if center and center.get('active'):
        point=np.asarray(center['center_base_m']);extent.append(point)
        ax.scatter(*point,c='magenta',marker='x',s=75,label='Visible 3D target centre')
    points=np.asarray(extent);mid=(points.min(0)+points.max(0))/2;radius=max(float(np.ptp(points,axis=0).max())*.6,.10)
    for setter,value in zip((ax.set_xlim,ax.set_ylim,ax.set_zlim),mid):setter(value-radius,value+radius)
    ax.set(xlabel='base_link X (m)',ylabel='Y (m)',zlabel='Z (m)')
    ax.set_box_aspect((1,1,1));ax.set_proj_type('ortho');ax.view_init(90 if top else 23,-90 if top else -65)
    if top:ax.set_zticks([]);ax.set_zlabel('')
    ax.set_title(('Top view' if top else 'Robot-frame view')+f': {candidate_name}\nDepth {depth*1000:.0f} mm, not measured penetration'+('' if paired else '\nNo matching cloud'))
    ax.legend(fontsize=7,loc='upper left')
