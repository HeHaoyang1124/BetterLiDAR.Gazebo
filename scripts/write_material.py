from pygltflib import GLTF2


def write_material_extras(glb_path, body_reflectance, sticker_reflectance):
    gltf = GLTF2().load(glb_path)

    # material 0: cone body
    mat_body = gltf.materials[0]
    mat_body.extras = {
        "lidar_lambert": {
            "reflectance": body_reflectance
        }
    }

    # material 1: cone sticker
    mat_sticker = gltf.materials[1]
    mat_sticker.extras = {
        "lidar_lambert": {
            "reflectance": sticker_reflectance
        }
    }
    gltf.save_binary(glb_path)
    print(f"written {glb_path}")

if __name__ == "__main__":
    write_material_extras("blue_cone.glb", 0.14, 0.57)
    write_material_extras("yellow_cone.glb", 0.14, 0.02)
