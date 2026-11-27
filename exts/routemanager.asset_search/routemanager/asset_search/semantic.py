"""本地多语句向量检索；模型和目录向量均缓存在数据盘。"""
import hashlib
import os
import re
import tempfile
from functools import lru_cache
from pathlib import Path

MODEL = "sentence-transformers/paraphrase-multilingual-MiniLM-L12-v2"
REVISION = "e8f8c211226b894fcb81acc59f3b34ba3efd5f42"
WEIGHTS = "onnx/model_quint8_avx2.onnx"


@lru_cache(maxsize=1)
def encoder(directory):
    from huggingface_hub import hf_hub_download
    from tokenizers import Tokenizer
    import onnxruntime as ort

    def get(filename):
        local = directory / REVISION / filename
        if local.is_file():
            return str(local)
        return hf_hub_download(MODEL, filename, revision=REVISION, local_dir=directory / REVISION,
                               token=False, etag_timeout=8)

    tokenizer = Tokenizer.from_file(get("tokenizer.json"))
    tokenizer.enable_truncation(max_length=64)
    tokenizer.enable_padding(pad_id=tokenizer.token_to_id("<pad>"), pad_token="<pad>")
    options = ort.SessionOptions()
    options.intra_op_num_threads = 3
    options.inter_op_num_threads = 1
    return tokenizer, ort.InferenceSession(get(WEIGHTS), sess_options=options, providers=["CPUExecutionProvider"])


def encode(texts, directory):
    import numpy as np
    tokenizer, session = encoder(directory)
    embeddings = []
    for start in range(0, len(texts), 32):
        batch = tokenizer.encode_batch(texts[start:start + 32])
        mask = np.asarray([x.attention_mask for x in batch], dtype=np.int64)
        feed = {"input_ids": np.asarray([x.ids for x in batch], dtype=np.int64),
                "attention_mask": mask}
        if any(i.name == "token_type_ids" for i in session.get_inputs()):
            feed["token_type_ids"] = np.zeros_like(mask)
        hidden = session.run(None, feed)[0]
        pooled = (hidden * mask[:, :, None].astype(np.float32)).sum(axis=1) / mask.sum(axis=1, keepdims=True)
        embeddings.append((pooled / np.maximum(np.linalg.norm(pooled, axis=1, keepdims=True), 1e-9)).astype(np.float32))
    return np.concatenate(embeddings)


def description(asset):
    words = re.sub(r"(?<=[a-z])(?=[A-Z])", " ", asset.name)
    words = re.sub(r"\b(?:sft|genie|benchmark)\b|\b(?:[a-z]\d{2}|\d{3})\b", " ", words.replace("_", " "))
    return " ".join(dict.fromkeys((asset.label if asset.label != asset.name else "", words, asset.keywords))).strip()


@lru_cache(maxsize=6)
def index(texts, directory):
    import numpy as np
    digest = hashlib.sha256("\0".join(texts).encode()).hexdigest()
    folder = directory / REVISION / "index"
    path = folder / (digest + ".npy")
    if path.is_file():
        try:
            vectors = np.load(path, allow_pickle=False)
            if vectors.shape == (len(texts), 384) and vectors.dtype == np.float32:
                return vectors
        except (ValueError, OSError):
            pass
    vectors = encode(texts, directory)
    folder.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(dir=folder, delete=False) as output:
        try:
            np.save(output, vectors, allow_pickle=False)
            output.close()
            os.replace(output.name, path)
        finally:
            Path(output.name).unlink(missing_ok=True)
    return vectors


def similarities(query, assets, directory):
    import numpy as np
    texts = tuple(description(a) for a in assets)
    # 许多只差编号的物体共用描述。先编码唯一文本，再按资产顺序取回。
    unique = tuple(dict.fromkeys(texts))
    vecs = index(unique, directory)
    scores = np.einsum("ij,j->i", vecs, encode([query], directory)[0])
    lookup = dict(zip(unique, scores))
    return [float(lookup[t]) for t in texts]
