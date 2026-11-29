import os
import numpy as np
import tensorflow as tf

tflite_path = "koda_kws.tflite"

if os.path.exists(tflite_path):
    with open(tflite_path, "rb") as f:
        data = f.read()
    print(f"Loaded trained model: {tflite_path} ({len(data)} bytes)")
else:
    model = tf.keras.Sequential([
        tf.keras.layers.Input(shape=(49, 10, 1)),
        tf.keras.layers.Conv2D(4, 3, activation="relu"),
        tf.keras.layers.Flatten(),
        tf.keras.layers.Dense(12, activation="softmax"),
    ])

    def rep():
        for _ in range(10):
            yield [np.random.rand(1, 49, 10, 1).astype(np.float32)]

    conv = tf.lite.TFLiteConverter.from_keras_model(model)
    conv.optimizations = [tf.lite.Optimize.DEFAULT]
    conv.representative_dataset = rep
    conv.target_spec.supported_ops = [tf.lite.OpsSet.TFLITE_BUILTINS_INT8]
    conv.inference_input_type = tf.int8
    conv.inference_output_type = tf.int8
    data = conv.convert()
    print(f"Generated quantized INT8 model ({len(data)} bytes)")

out_dir = os.path.join("koda_esp32", "include")
os.makedirs(out_dir, exist_ok=True)
out_header = os.path.join(out_dir, "model_data.h")

with open(out_header, "w", encoding="utf-8") as f:
    f.write("#pragma once\n")
    f.write("#include <cstdint>\n\n")
    f.write(f"constexpr unsigned int g_koda_model_len = {len(data)};\n")
    f.write("alignas(16) const unsigned char g_koda_model_data[] = {\n")
    for i in range(0, len(data), 16):
        chunk = ", ".join(f"0x{b:02x}" for b in data[i:i+16])
        f.write(f"    {chunk},\n")
    f.write("};\n")

print(f"Exported C++ header successfully -> {out_header}")