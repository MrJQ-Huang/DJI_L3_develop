import * as T from "./vendor/three.module.js";
import { STLLoader } from "./vendor/STLLoader.js";

// URDF origins are fixed-axis roll, pitch, yaw. Apply the joint motion after origin.
const vec = (node, key) => (node?.getAttribute(key) || "0 0 0").trim().split(/\s+/).map(Number);
function origin(group, node) {
  const o = node.querySelector("origin");
  group.position.fromArray(vec(o, "xyz"));
  group.rotation.set(...vec(o, "rpy"), "ZYX");
}
export async function x30(root) {
  const res = await fetch("/robot_model/X30.urdf");
  const doc = new DOMParser().parseFromString(await res.text(), "application/xml");
  const links = {},
    joints = [],
    cache = new Map(),
    loads = [],
    loader = new STLLoader();
  const colors = {
    silver: 0xc2c9d4,
    titanium: 0x949eae,
    gunmetal: 0x404754,
    carbon: 0x333842,
    rubber: 0x171921,
    front_led: 0x0af5b8,
    rear_led: 0xeb2e2e,
    front_lidar: 0x207c94,
  };
  for (const link of doc.querySelectorAll("link[name]")) {
    const group = new T.Group();
    group.name = link.getAttribute("name");
    links[group.name] = group;
    for (const v of link.querySelectorAll("visual")) {
      const shape = v.querySelector("geometry").firstElementChild;
      const kind = v.querySelector("material")?.getAttribute("name").replace("x30_", "");
      const color = colors[kind] ?? 0xc2c9d4;
      const material = kind?.endsWith("led")
        ? new T.MeshBasicMaterial({ color })
        : new T.MeshStandardMaterial({ color, roughness: 0.48, metalness: 0.28 });
      const add = (geo) => {
        const m = new T.Mesh(geo, material);
        origin(m, v);
        group.add(m);
      };
      switch (shape.tagName) {
        case "mesh": {
          const url = "/meshes/" + shape.getAttribute("filename").split("/").pop();
          if (!cache.has(url)) cache.set(url, loader.loadAsync(url));
          loads.push(cache.get(url).then(add));
          break;
        }
        case "box":
          add(new T.BoxGeometry(...vec(shape, "size")));
          break;
        case "sphere":
          add(new T.SphereGeometry(+shape.getAttribute("radius"), 16, 12));
          break;
        case "cylinder": {
          const r = +shape.getAttribute("radius");
          add(new T.CylinderGeometry(r, r, +shape.getAttribute("length"), 24).rotateX(Math.PI / 2));
        }
      }
    }
  }
  const key = (s) => s.toLowerCase().replace(/_joint$/, "");
  for (const j of doc.querySelectorAll("joint")) {
    const mount = new T.Group(),
      child = links[j.querySelector("child").getAttribute("link")];
    origin(mount, j);
    links[j.querySelector("parent").getAttribute("link")].add(mount);
    mount.add(child);
    if (j.querySelector("axis"))
      joints.push([
        child,
        key(j.getAttribute("name")),
        new T.Vector3(...vec(j.querySelector("axis"), "xyz")).normalize(),
      ]);
  }
  if (joints.length !== 12 || cache.size !== 8) throw Error("X30 URDF 结构异常");
  await Promise.all(loads);
  root.add(
    links.base_link,
    new T.ArrowHelper(new T.Vector3(1, 0, 0), new T.Vector3(0.52, 0, 0.04), 0.78, 0x0af5b8, 0.2, 0.14),
  );
  return ([names, positions] = [[], []]) => {
    const data = new Map(names.map((n, i) => [key(n), positions[i]]));
    for (const [obj, name, axis] of joints) {
      const angle = data.get(name);
      obj.setRotationFromAxisAngle(
        axis,
        Number.isFinite(angle) ? angle : name.endsWith("knee") ? 1.44 : name.endsWith("hipy") ? -0.72 : 0,
      );
    }
  };
}
