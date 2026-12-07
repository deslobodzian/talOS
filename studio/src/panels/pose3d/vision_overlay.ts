// Camera FOV frustum wireframes (chassis-local) and field-frame AprilTag quads
// colored by live/recorded `/sim/state/vision` visibility bitmasks (REQ-DEV-56).

import * as THREE from 'three';

import {
  isTagVisibleInMask,
  type SimSceneCamera,
  type SimSceneTag,
  type Vec3,
  type VisionVisibilityState
} from '../../data/sim_scene';
import {quatFromWxyz} from './scene_geometry';

export type TagVisualTone = 'visible'|'occluded'|'unknown';

// Colors for AprilTag visibility states:
//   - visible:  clear emerald green (at least one camera sees this tag)
//   - occluded: muted slate with amber trim (vision active, no camera sees tag)
//   - unknown:  neutral steel slate (`/sim/state/vision` absent)
export const TAG_TONE_COLORS: Readonly<Record<TagVisualTone, {face: string; frame: string}>> = {
  visible: {face: '#22c55e', frame: '#86efac'},
  occluded: {face: '#475569', frame: '#d99a3e'},
  unknown: {face: '#4c6273', frame: '#7f95a9'}
};

// Camera mount Euler order matches ChassisPose (intrinsic Z-Y'-X'').
export function cameraMountEuler(rpy: Vec3): THREE.Euler {
  return new THREE.Euler(rpy[0], rpy[1], rpy[2], 'ZYX');
}

// Determines how a tag should be colored from the current `/sim/state/vision`
// telemetry without fabricating occlusion when vision telemetry is absent.
export function tagVisualTone(tagId: number, vision: VisionVisibilityState): TagVisualTone {
  if (!vision.available) return 'unknown';
  return isTagVisibleInMask(vision.any_visible_mask, tagId) ? 'visible' : 'occluded';
}

// Builds a camera FOV frustum wireframe in camera-local coordinates:
//   +X = optical forward, +Y = left, +Z = up.
// Includes 4 corner rays from apex to max_range_m, the far-plane rectangle,
// and a subtle near-plane rectangle at 0.16 m.
export function buildCameraFrustumGeometry(camera: SimSceneCamera): THREE.BufferGeometry {
  const farX = camera.max_range_m;
  const nearX = Math.min(0.16, farX * 0.25);
  const tanH = Math.tan(camera.hfov_rad / 2);
  const tanV = Math.tan(camera.vfov_rad / 2);
  const farY = farX * tanH;
  const farZ = farX * tanV;
  const nearY = nearX * tanH;
  const nearZ = nearX * tanV;

  const segments: number[] = [];
  const pushSeg = (a: Vec3, b: Vec3) => {
    segments.push(a[0], a[1], a[2], b[0], b[1], b[2]);
  };

  const apex: Vec3 = [0, 0, 0];
  const farTL: Vec3 = [farX, farY, farZ];
  const farTR: Vec3 = [farX, -farY, farZ];
  const farBR: Vec3 = [farX, -farY, -farZ];
  const farBL: Vec3 = [farX, farY, -farZ];

  const nearTL: Vec3 = [nearX, nearY, nearZ];
  const nearTR: Vec3 = [nearX, -nearY, nearZ];
  const nearBR: Vec3 = [nearX, -nearY, -nearZ];
  const nearBL: Vec3 = [nearX, nearY, -nearZ];

  // Rays from apex to far corners.
  pushSeg(apex, farTL);
  pushSeg(apex, farTR);
  pushSeg(apex, farBR);
  pushSeg(apex, farBL);

  // Far plane rectangle.
  pushSeg(farTL, farTR);
  pushSeg(farTR, farBR);
  pushSeg(farBR, farBL);
  pushSeg(farBL, farTL);

  // Near plane rectangle.
  pushSeg(nearTL, nearTR);
  pushSeg(nearTR, nearBR);
  pushSeg(nearBR, nearBL);
  pushSeg(nearBL, nearTL);

  const geo = new THREE.BufferGeometry();
  geo.setAttribute('position', new THREE.Float32BufferAttribute(segments, 3));
  return geo;
}

type CameraHandles = {
  cameraId: number;
  housingMat: THREE.MeshStandardMaterial;
  frustumMat: THREE.LineBasicMaterial;
};

type TagHandles = {
  tagId: number;
  plateMat: THREE.MeshStandardMaterial;
  borderMat: THREE.LineBasicMaterial;
  normalMat: THREE.LineBasicMaterial;
};

// Builds a disposable Group containing all robot-mounted camera markers and
// FOV frustum wireframes (in chassis-local coordinates). Call
// `updateCamerasVisibility` on telemetry updates for zero per-frame allocation.
export function buildCamerasGroup(
    cameras: readonly SimSceneCamera[],
    vision: VisionVisibilityState): THREE.Group {
  const root = new THREE.Group();
  root.name = 'sim-cameras';
  const handles: CameraHandles[] = [];
  const housingGeo = new THREE.BoxGeometry(0.05, 0.07, 0.05);
  for (const cam of cameras) {
    const camGroup = new THREE.Group();
    camGroup.name = cam.name;
    camGroup.position.set(cam.pos_m[0], cam.pos_m[1], cam.pos_m[2]);
    camGroup.rotation.copy(cameraMountEuler(cam.rpy_rad));

    const housingMat = new THREE.MeshStandardMaterial({
      color: '#7aa2ff',
      roughness: 0.4,
      metalness: 0.3
    });
    camGroup.add(new THREE.Mesh(housingGeo, housingMat));

    const frustumGeo = buildCameraFrustumGeometry(cam);
    const frustumMat = new THREE.LineBasicMaterial({
      color: '#6ca3d9',
      transparent: true,
      opacity: 0.32
    });
    camGroup.add(new THREE.LineSegments(frustumGeo, frustumMat));

    root.add(camGroup);
    handles.push({cameraId: cam.camera_id, housingMat, frustumMat});
  }
  root.userData.handles = handles;
  updateCamerasVisibility(root, vision);
  return root;
}

export function updateCamerasVisibility(
    root: THREE.Group, vision: VisionVisibilityState): void {
  const handles = root.userData.handles as CameraHandles[]|undefined;
  if (!handles) return;
  const activeMaskById = new Map<number, bigint>();
  if (vision.available) {
    for (const c of vision.cameras) {
      activeMaskById.set(c.camera_id, c.visible_tag_mask);
    }
  }
  for (const h of handles) {
    const seesTag = vision.available && (activeMaskById.get(h.cameraId) ?? 0n) !== 0n;
    h.housingMat.color.set(seesTag ? '#34d399' : '#7aa2ff');
    h.frustumMat.color.set(seesTag ? '#34d399' : '#6ca3d9');
    h.frustumMat.opacity = seesTag ? 0.68 : 0.30;
  }
}

// Builds a disposable Group containing all field AprilTags oriented by
// `tag.quat_wxyz` (local +X = outward face normal, YZ plane = tag square).
// Call `updateTagsVisibility` on telemetry updates for zero per-frame allocation.
export function buildTagsGroup(
    tags: readonly SimSceneTag[],
    vision: VisionVisibilityState): THREE.Group {
  const root = new THREE.Group();
  root.name = 'sim-tags';
  const handles: TagHandles[] = [];
  for (const tag of tags) {
    const tagGroup = new THREE.Group();
    tagGroup.name = `tag-${tag.id}`;
    tagGroup.position.set(tag.pos_m[0], tag.pos_m[1], tag.pos_m[2]);
    tagGroup.quaternion.copy(quatFromWxyz(tag.quat_wxyz));

    // Thin slab in the local YZ plane (outward normal along +X).
    const plateGeo = new THREE.BoxGeometry(0.016, tag.size_m, tag.size_m);
    const plateMat = new THREE.MeshStandardMaterial({
      color: TAG_TONE_COLORS.unknown.face,
      emissive: '#000000',
      roughness: 0.55,
      metalness: 0.05
    });
    tagGroup.add(new THREE.Mesh(plateGeo, plateMat));

    const borderGeo = new THREE.EdgesGeometry(plateGeo);
    const borderMat = new THREE.LineBasicMaterial({color: TAG_TONE_COLORS.unknown.frame});
    tagGroup.add(new THREE.LineSegments(borderGeo, borderMat));

    // Outward normal tick along +X so tag facing is clear from any orbit angle.
    const normalLen = Math.max(0.08, tag.size_m * 0.6);
    const normalGeo = new THREE.BufferGeometry();
    normalGeo.setAttribute(
        'position',
        new THREE.Float32BufferAttribute([0.008, 0, 0, 0.008 + normalLen, 0, 0], 3));
    const normalMat = new THREE.LineBasicMaterial({color: TAG_TONE_COLORS.unknown.frame});
    tagGroup.add(new THREE.LineSegments(normalGeo, normalMat));

    root.add(tagGroup);
    handles.push({tagId: tag.id, plateMat, borderMat, normalMat});
  }
  root.userData.handles = handles;
  updateTagsVisibility(root, vision);
  return root;
}

export function updateTagsVisibility(
    root: THREE.Group, vision: VisionVisibilityState): void {
  const handles = root.userData.handles as TagHandles[]|undefined;
  if (!handles) return;
  for (const h of handles) {
    const tone = tagVisualTone(h.tagId, vision);
    const palette = TAG_TONE_COLORS[tone];
    h.plateMat.color.set(palette.face);
    h.plateMat.emissive.set(tone === 'visible' ? '#14532d' : '#000000');
    h.borderMat.color.set(palette.frame);
    h.normalMat.color.set(palette.frame);
  }
}
