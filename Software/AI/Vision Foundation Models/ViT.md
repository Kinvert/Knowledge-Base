# ViT (Vision Transformer)

Vision Transformers (ViTs) turn an image into a sequence of patches and use a [[Transformer]] encoder to let the patches exchange information. A patch showing a curved metal edge might belong to a wheel, a bowl or a gauge. Attention lets its representation depend on the rest of the scene.

Parent: [[Vision Foundation Models]]

---

## 🧩 From RGB pixels to tokens

In **ViT-B/16**, `B` means the Base model size and `/16` means a patch is 16 pixels on each side. The suffix does not specify the number of patches or the image resolution.

For one 224 × 224 RGB image, the original classifier works as follows:

| Stage | Output shape | Operation |
|---|---|---|
| Input | `224 × 224 × 3` | Resize and normalize the image |
| Patch grid | `14 × 14 × 16 × 16 × 3` | Split into non-overlapping squares |
| Flattened patches | `196 × 768` | Collect 16 × 16 × 3 values per square |
| Patch embeddings | `196 × 768` | Apply the same learned linear projection to each patch |
| Encoder input | `197 × 768` | Prepend a learned class token and add position embeddings |
| Encoder output | `197 × 768` | Apply 12 Base encoder blocks |
| Classification | `K` | Read the final class token and predict scores for K classes |

Both widths happen to be 768 here. The first comes from pixel count, the second from model design. A ViT-B/32 instead projects **3,072** RGB values per patch into the same 768-dimensional space.

A convolution with kernel size and stride both equal to the patch size implements the shared projection without explicitly constructing a list of crops. The original ViT does not need a deep convolutional network before attention.

---

## ⚙️ What one encoder block does

For a sequence $X$, the original pre-normalization block has two residual updates:

$$
Y = X + \operatorname{Attention}(\operatorname{LayerNorm}(X))
$$
$$
Z = Y + \operatorname{MLP}(\operatorname{LayerNorm}(Y)).
$$

- **Attention mixes positions.** Each head forms queries, keys and values. Every patch can use evidence from any other patch, including one on the far side of the frame.
- **The MLP mixes channels.** The same feed-forward network transforms each position independently.
- **Residual connections** preserve a direct path for the previous features. Neither update reduces the grid size in a plain ViT.

Without position information, shuffling the patch tokens would simply shuffle their outputs, leaving a class-token readout unchanged. The original model learns a position vector for each slot. When fine-tuning at a new resolution, its patch position vectors can be reshaped to a grid and interpolated; the class position stays separate.

---

## 📐 What resolution costs

For height $H$ and width $W$ divisible by patch side $P$, there are $N=(H/P)(W/P)$ patches. Each global attention head compares every query with every key. The table counts patch pairs only, before any special tokens.

| Input | Patch side | Grid | Patches | Pairs per head |
|---|---:|---:|---:|---:|
| 224 × 224 | 32 | 7 × 7 | 49 | 2,401 |
| 224 × 224 | 16 | 14 × 14 | 196 | 38,416 |
| 224 × 224 | 14 | 16 × 16 | 256 | 65,536 |
| 384 × 384 | 16 | 24 × 24 | 576 | 331,776 |
| 448 × 448 | 16 | 28 × 28 | 784 | 614,656 |
| 448 × 448 | 14 | 32 × 32 | 1,024 | 1,048,576 |

Doubling both image dimensions at fixed patch size gives four times as many patches and sixteen times as many patch pairs. It does **not** imply sixteen times the total runtime. Projections and MLPs scale linearly in token count at fixed width, and efficient attention kernels need not store the full score matrix.

For a tiny printed serial number, increasing resolution can preserve strokes lost during resizing. Decreasing patch size after the image has already been downsampled cannot recover those strokes.

---

## 🔎 Which output should a task use?

- **Class token:** the original learned `[CLS]` token gathers evidence for [[Image Classification]]. It has no image coordinate.
- **Mean pooling:** [[Plain ViT]] averages the final patch features instead. It still produces one image-level vector.
- **Attention pooling:** a learned query can weight patches unequally to produce a retrieval embedding, as in [[SigLIP 2]].
- **Patch grid:** discard any special tokens and reshape the remaining sequence to its actual grid for [[Semantic Segmentation]]. A decoder must still turn coarse features into pixel predictions.
- **Visual prefix:** [[PaliGemma]] projects a sequence of patch features to the width of a language model instead of pooling it into one vector.

A checkpoint trained with one readout need not work with another. Averaging tokens from a class-token model at inference is not equivalent to training with average pooling.

---

## 🔗 Architecture versus training

Alexey Dosovitskiy, Lucas Beyer and colleagues introduced the original ViT in *An Image is Worth 16x16 Words*. Their central experiment was large-scale supervised pretraining followed by transfer. Beyer’s later ImageNet-only baseline asks a different question: how much can a better training recipe change the result?

The encoder itself does not require class labels. [[JEPA]] can train it to predict hidden features; [[SigLIP]] can train it alongside a text encoder. The resulting checkpoints share a kind of network, not a common embedding space.

---

## 📚 Primary sources

- [Dosovitskiy et al. — An Image is Worth 16x16 Words](https://arxiv.org/abs/2010.11929) — architecture, scaling and transfer.
- [Google Research — Vision Transformer](https://github.com/google-research/vision_transformer) — reference models and pretrained weights.
- [Beyer, Zhai and Kolesnikov — Better plain ViT baselines for ImageNet-1k](https://arxiv.org/abs/2205.01580) — alternative pooling, positions and training recipe.
