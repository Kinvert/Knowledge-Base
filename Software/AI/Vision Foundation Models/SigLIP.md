# SigLIP (Sigmoid Loss for Language Image Pre-Training)

SigLIP learns to score whether an image and a piece of text go together. A photograph can match both “a blue bin” and “a container of washers.” SigLIP scores each pair separately, so adding the second description does not take probability mass away from the first.

Parent: [[Vision Foundation Models]]

---

## 🧩 Two encoders, one comparison

A **dual encoder** processes the two inputs independently until the final comparison.

1. An image encoder, typically a [[ViT]], turns patches into features and pools them into one image vector.
2. A text encoder processes the caption and produces one text vector of matching width.
3. Normalize both vectors to unit length. Their dot product is now cosine similarity.
4. Apply a learned positive scale $a$ and bias $b$ to get a logit. Apply the sigmoid to get a bounded match score.

$$
s_{ij}=a\,v_i^\top t_j+b, \qquad \sigma(s_{ij})=\frac{1}{1+e^{-s_{ij}}}.
$$

For one checkpoint, scaling, adding a shared bias and applying sigmoid preserve the ranking. Searching normalized [[Embeddings]] by dot product is therefore enough for ranking. A raw cosine similarity and a sigmoid score are **not** interchangeable for thresholding.

---

## 🔢 What happens in a training batch?

Consider three paired examples. The table shows training labels, not model predictions.

| Image | “blue bin” | “steel washers” | “red toolbox” |
|---|---:|---:|---:|
| Blue bin full of washers | +1 | −1 | −1 |
| Loose washers on a table | −1 | +1 | −1 |
| Closed red toolbox | −1 | −1 | +1 |

The diagonal gives three known pairs. All six other combinations are treated as negatives in the standard construction. The first photograph really does contain washers: an off-diagonal pair can be a **false negative**.

For a batch of $B$ image–caption pairs and labels $y_{ij}$ of +1 or −1, the paper’s loss is:

$$
\mathcal{L}=-\frac{1}{B}\sum_{i=1}^{B}\sum_{j=1}^{B}\log\sigma(y_{ij}s_{ij}).
$$

A positive pair rewards a large positive logit. A negative pair rewards a large negative one. The bias helps handle the imbalance: each image has one designated positive and $B-1$ negatives.

The absence of a softmax denominator lets workers compute blocks of pair losses independently. Comparing every image with every text still takes $B^2$ pair scores and may require exchanging features between devices. The entire score matrix need not be resident at once.

---

## ⚖️ SigLIP versus CLIP

| Property | CLIP | SigLIP |
|---|---|---|
| Training question | Which caption belongs to this image, and vice versa? | Does this image–caption pair match? |
| Training normalization | Softmax across rows and columns | Sigmoid on individual logits |
| Other examples | Enter the normalizing denominators | Supply additional binary training pairs |
| Candidate added at inference | Changes softmax shares, not existing raw logits | Leaves existing pair scores unchanged |
| Retrieval | Rank aligned vectors | Rank aligned vectors |
| Free-form answers | Requires a separate generator | Requires a separate generator |

Both models can rank candidates without a softmax. Neither training method guarantees a calibrated probability that an object is present in a new camera domain.

---

## 🧪 Adding an overlapping label

Use illustrative logits, not a model run. Initially compare “blue bin” with “red toolbox.” Then add “container of washers.”

```python
from math import exp

for logits in ([2, -2], [2, -2, 2]):
    sigmoid = 1 / (1 + exp(-logits[0]))
    softmax = exp(logits[0]) / sum(exp(x) for x in logits)
    print(f"blue bin: sigmoid={sigmoid:.3f}, softmax={softmax:.3f}")
```

The blue-bin sigmoid stays at **0.881**. Its softmax share falls from **0.982** to **0.495** even though the image and the first caption did not change. The extra candidate changes the question that softmax answers.

---

## 🔍 Using a checkpoint for search

- With `google/siglip-base-patch16-224`, use its matching processor for image normalization and text tokenization. The model card uses `padding="max_length"` and applies sigmoid to `logits_per_image`.
- For a fixed catalog, encode images once and store the normalized pooled outputs. At query time run only the text encoder and retrieve nearest vectors.
- For zero-shot [[Image Classification]], precompute descriptions of the candidate classes instead. Include confusing alternatives when measuring errors.
- If “none of the above” is valid, choose a rejection threshold on representative held-out pairs. A top-ranked result exists even when every candidate is wrong.

A global match cannot tell you which pixels belong to the washers. Keep spatial features for localization or use a model trained to generate coordinates.

---

## 🔗 Related models

- [[SigLIP 2]] — retains the pair loss and adds multilingual, region-level and self-supervised training.
- [[PaliGemma]] — takes patch features from the image side of SigLIP and connects them to a language model.
- [[JEPA]] — learns visual features by predicting other features rather than matching captions.

---

## 📚 Sources

- [Zhai, Mustafa, Kolesnikov and Beyer — Sigmoid Loss for Language Image Pre-Training](https://arxiv.org/abs/2303.15343)
- [Radford et al. — Learning Transferable Visual Models From Natural Language Supervision](https://arxiv.org/abs/2103.00020) — CLIP.
- [SigLIP Base/16 model card and inference example](https://huggingface.co/google/siglip-base-patch16-224)
