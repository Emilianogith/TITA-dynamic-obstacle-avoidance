import struct
import re
import os
import sys

def is_ascii_stl(path):
    with open(path, 'rb') as f:
        header = f.read(256)
    try:
        text = header.decode('ascii', errors='ignore').lower()
        return 'solid' in text[:80]
    except:
        return False

def ascii_to_binary_stl(input_path):
    with open(input_path, 'r') as f:
        content = f.read()

    normal_pattern = re.compile(r'facet normal\s+([\d.eE+\-]+)\s+([\d.eE+\-]+)\s+([\d.eE+\-]+)')
    vertex_pattern = re.compile(r'vertex\s+([\d.eE+\-]+)\s+([\d.eE+\-]+)\s+([\d.eE+\-]+)')

    normals = normal_pattern.findall(content)
    vertices = vertex_pattern.findall(content)

    if len(normals) == 0:
        print(f"  SKIP (no triangles found, may already be binary): {input_path}")
        return

    assert len(vertices) == len(normals) * 3, f"Malformed STL: {input_path}"

    with open(input_path, 'wb') as f:
        f.write(b'\0' * 80)
        f.write(struct.pack('<I', len(normals)))
        for i, normal in enumerate(normals):
            f.write(struct.pack('<3f', *[float(x) for x in normal]))
            for j in range(3):
                v = vertices[i * 3 + j]
                f.write(struct.pack('<3f', *[float(x) for x in v]))
            f.write(struct.pack('<H', 0))

    print(f"  OK  [{len(normals)} triangles] {os.path.basename(input_path)}")

def convert_directory(mesh_dir):
    stl_files = [f for f in os.listdir(mesh_dir) if f.lower().endswith('.stl')]
    if not stl_files:
        print(f"No STL files found in {mesh_dir}")
        return

    print(f"Found {len(stl_files)} STL files in {mesh_dir}\n")
    converted = 0
    for fname in sorted(stl_files):
        path = os.path.join(mesh_dir, fname)
        if is_ascii_stl(path):
            ascii_to_binary_stl(path)
            converted += 1
        else:
            print(f"  -- [already binary] {fname}")

    print(f"\nDone. Converted {converted}/{len(stl_files)} files.")

if __name__ == "__main__":
    mesh_dir = sys.argv[1] if len(sys.argv) > 1 else "../tita_mj_description/meshes_titaV2"
    convert_directory(mesh_dir)