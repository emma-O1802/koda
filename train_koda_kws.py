import os
import numpy as np
import tensorflow as tf

# ترتيب الكلاسات الـ 12 (تأكد من مطابقته لترتيب index -> label في main.cpp)
CLASSES = [
    "silence",     # 0
    "unknown",     # 1
    "cut_gas",     # 2
    "stop",        # 3
    "cut_power",   # 4
    "off",         # 5
    "restore",     # 6
    "on",          # 7
    "status",      # 8
    "temp",        # 9
    "gas_check",   # 10
    "alarm_off",   # 11
]

INPUT_SHAPE = (49, 10, 1)
DATASET_DIR = "dataset_kws"   # ضع مجلدات الكلاسات هنا: dataset_kws/cut_gas/*.wav مثلاً
TFLITE_OUT = "koda_kws.tflite"
HEADER_OUT = os.path.join("koda_esp32", "include", "model_data.h")


def extract_mfcc_49x10(wav_path: str) -> np.ndarray:
    """يستخرج ميزات صوتية بشكل (49, 10, 1) من ملف WAV (16kHz)."""
    audio_bytes = tf.io.read_file(wav_path)
    waveform, sample_rate = tf.audio.decode_wav(audio_bytes, desired_channels=1, desired_samples=16000)
    waveform = tf.squeeze(waveform, axis=-1)

    # STFT بإطار 30ms وخطوة ~20ms لإنتاج 49 فريم زمني تقريباً
    stft = tf.signal.stft(waveform, frame_length=480, frame_step=320, fft_length=512)
    spectrogram = tf.abs(stft)

    num_spectrogram_bins = spectrogram.shape[-1]
    linear_to_mel = tf.signal.linear_to_mel_weight_matrix(
        num_mel_bins=20,
        num_spectrogram_bins=num_spectrogram_bins,
        sample_rate=16000,
        lower_edge_hertz=80.0,
        upper_edge_hertz=7600.0,
    )
    mel_spectrogram = tf.matmul(spectrogram, linear_to_mel)
    log_mel = tf.math.log(mel_spectrogram + 1e-6)
    mfcc = tf.signal.mfccs_from_log_mel_spectrograms(log_mel)[..., :10]  # أول 10 معاملات

    # ضبط الطول الزمني على 49 فريم بالضبط
    current_frames = tf.shape(mfcc)[0]
    mfcc = tf.cond(
        current_frames >= 49,
        lambda: mfcc[:49, :],
        lambda: tf.pad(mfcc, [[0, 49 - current_frames], [0, 0]]),
    )
    return mfcc[..., tf.newaxis].numpy().astype(np.float32)


def build_synthetic_dataset(samples_per_class: int = 40):
    """بيانات اصطناعية سريعة لاختبار دورة التدريب والتصدير قبل توفر ملفات WAV."""
    rng = np.random.default_rng(42)
    X_list, y_list = [], []
    for class_idx in range(len(CLASSES)):
        base_pattern = rng.normal(loc=class_idx * 0.25, scale=0.4, size=INPUT_SHAPE).astype(np.float32)
        for _ in range(samples_per_class):
            noise = rng.normal(0.0, 0.25, size=INPUT_SHAPE).astype(np.float32)
            X_list.append(base_pattern + noise)
            y_list.append(class_idx)
    X = np.array(X_list, dtype=np.float32)
    y = np.array(y_list, dtype=np.int32)
    perm = rng.permutation(len(X))
    return X[perm], y[perm]


def load_dataset():
    X_list, y_list = [], []
    found_wav = False

    if os.path.isdir(DATASET_DIR):
        for idx, label in enumerate(CLASSES):
            class_dir = os.path.join(DATASET_DIR, label)
            if not os.path.isdir(class_dir):
                continue
            for fname in os.listdir(class_dir):
                if fname.lower().endswith(".wav"):
                    found_wav = True
                    fpath = os.path.join(class_dir, fname)
                    X_list.append(extract_mfcc_49x10(fpath))
                    y_list.append(idx)

           if not found_wav:
        if os.environ.get("KODA_ALLOW_SYNTHETIC") != "1":
            raise SystemExit("No .wav files in dataset_kws/. Refusing to export a model trained on random data. "
                             "Set KODA_ALLOW_SYNTHETIC=1 only for a pipeline test.")
        print("[INFO] No .wav files found in dataset_kws/. Generating synthetic (49,10,1) samples for pipeline test...")
        return build_synthetic_dataset(samples_per_class=40)

    X = np.array(X_list, dtype=np.float32)
    y = np.array(y_list, dtype=np.int32)
    perm = np.random.default_rng(42).permutation(len(X))
    return X[perm], y[perm]


def build_model() -> tf.keras.Model:
    inputs = tf.keras.Input(shape=INPUT_SHAPE)
    x = tf.keras.layers.Conv2D(16, (3, 3), padding="same", activation="relu")(inputs)
    x = tf.keras.layers.MaxPooling2D((2, 2))(x)
    x = tf.keras.layers.Conv2D(24, (3, 3), padding="same", activation="relu")(x)
    x = tf.keras.layers.GlobalAveragePooling2D()(x)
    outputs = tf.keras.layers.Dense(len(CLASSES), activation="softmax")(x)
    return tf.keras.Model(inputs=inputs, outputs=outputs, name="koda_kws_cnn")


def export_int8_and_header(model: tf.keras.Model, X_train: np.ndarray):
    def representative_dataset():
        limit = min(len(X_train), 100)
        for i in range(limit):
            yield [X_train[i : i + 1].astype(np.float32)]

    converter = tf.lite.TFLiteConverter.from_keras_model(model)
    converter.optimizations = [tf.lite.Optimize.DEFAULT]
    converter.representative_dataset = representative_dataset
    converter.target_spec.supported_ops = [tf.lite.OpsSet.TFLITE_BUILTINS_INT8]
    converter.inference_input_type = tf.int8
    converter.inference_output_type = tf.int8

    tflite_model = converter.convert()
    with open(TFLITE_OUT, "wb") as f:
        f.write(tflite_model)
    print(f"[OK] Saved TFLite model -> {TFLITE_OUT} ({len(tflite_model)} bytes)")

    os.makedirs(os.path.dirname(HEADER_OUT), exist_ok=True)
    with open(HEADER_OUT, "w", encoding="utf-8") as f:
        f.write("#pragma once\n")
        f.write("#include <cstdint>\n\n")
        f.write(f"constexpr unsigned int g_koda_model_len = {len(tflite_model)};\n")
        f.write("alignas(16) const unsigned char g_koda_model_data[] = {\n")
        for i in range(0, len(tflite_model), 16):
            chunk = ", ".join(f"0x{b:02x}" for b in tflite_model[i : i + 16])
            f.write(f"    {chunk},\n")
        f.write("};\n")
    print(f"[OK] Exported C++ header -> {HEADER_OUT}")


def main():
    X, y = load_dataset()
    split = int(0.8 * len(X))
    X_train, y_train = X[:split], y[:split]
    X_val, y_val = X[split:], y[split:]

    model = build_model()
    model.compile(
        optimizer=tf.keras.optimizers.Adam(learning_rate=1e-3),
        loss="sparse_categorical_crossentropy",
        metrics=["accuracy"],
    )

    model.fit(
        X_train,
        y_train,
        validation_data=(X_val, y_val),
        epochs=15,
        batch_size=16,
        verbose=1,
    )

    export_int8_and_header(model, X_train)


if __name__ == "__main__":
    main()