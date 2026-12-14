# SigLIP 2

SigLIP 2 is a family of multilingual image and text encoders. It keeps the pairwise matching objective of [[SigLIP]] while training the image encoder to preserve more information about **where** things appear. Finding a photograph of a blue bin and identifying the blue bin on the left are different tests of the same encoder.

Parent: [[Vision Foundation Models]]

---

## 🧠 What changed in training?

A single pooled vector can match a caption without recording precise boundaries. SigLIP 2 applies additional training signals to the patch features *before* pooling.

| Training signal | What the model receives | What it must predict or match |
|---|---|---|
| Sigmoid image–text loss | Image and text vectors | Whether the pair matches |
| Captioning | Image features | A description of the image |
| Referring expression comprehension | Image and a phrase such as “left bin” | The region’s coordinates |
| Grounded captioning | Image and region coordinates | A description of that region |
| Local-to-global self-distillation | A local crop | A teacher’s representation of the full view |
| Masked feature prediction | A view with half its patch embeddings masked | Teacher features at the hidden locations |

The first stage combines pair matching with an auxiliary language decoder trained on captioning and localization tasks. The last 20% of the main training schedule adds the two teacher-based objectives. The teacher tracks a moving average of the student’s weights.

The decoder used for these training tasks is **not included in the released encoders**. A SigLIP 2 checkpoint can score supplied captions; it does not expose a caption generator. For generated text, a downstream system must supply a decoder.

The masked objective resembles [[JEPA]] in predicting representations instead of RGB pixels. Here it supplements image–text and language training rather than serving as the sole source of supervision.

---

## 🌐 What “multilingual” means here

The main recipe draws 90% of image–text pairs from English web pages and 10% from non-English pages. It lowercases text and uses a multilingual Gemma tokenizer with a 64-token text length. The earlier family also had multilingual **mSigLIP** checkpoints; the change is that multilingual support is part of the general SigLIP 2 recipe.

The paper evaluates more than English classification. For matched **ViT-B/16 at 256 × 256**, Table 1 reports these percentages. Retrieval uses recall at rank one: the first result must be correct.

| Evaluation | SigLIP | SigLIP 2 |
|---|---:|---:|
| ImageNet-1k zero-shot top-1 | 76.7 | 79.1 |
| COCO text → image | 49.1 | 53.2 |
| COCO image → text | 67.6 | 69.7 |
| Crossmodal-3600 text → image | 22.5 | 40.7 |
| Crossmodal-3600 image → text | 29.9 | 51.0 |

The largest gaps here are on multilingual retrieval. The comparison changes several aspects of training at once, so it cannot attribute those gains to the tokenizer alone. Test domain terminology in each language that matters to the application.

---

## 📐 Fixed resolution versus NaFlex

**Fixed-resolution** checkpoints use a prescribed image size. Resizing a photograph directly to a square is convenient for batching but distorts wide diagrams and tall receipts.

**NaFlex** checkpoints support several sequence lengths and approximate the input aspect ratio. A patch budget caps the number of image patches; it does not specify a single square resolution.

For example, consider a wide 4:1 label and 16-pixel patches:

| Processing choice | Image width × height | Grid width × height | Valid patches |
|---|---|---|---:|
| Force a square | 256 × 256 | 16 × 16 | 256 |
| Preserve 4:1 at the same budget | 512 × 128 | 32 × 8 | 256 |
| Preserve 4:1 with a larger budget | 1,024 × 256 | 64 × 16 | 1,024 |

For the same 256 tokens, the second layout gives letters twice the horizontal sampling but half the vertical sampling of the square. It keeps their proportions. If text is still too small, preserving aspect ratio alone will not fix it.

NaFlex rounds dimensions to patch multiples and interpolates positional embeddings to the resulting grid. When fewer valid patches fit than the budget allows, a mask excludes padding from attention and pooling. The paper trained with budgets of 128, 256, 576, 784 and 1,024 patches.

---

## 🔧 Which features to use

- **Retrieval:** use the paired, pooled image and text embeddings. A vector index needs one consistent model and preprocessing recipe.
- **[[Semantic Segmentation]] or [[Depth Estimation]]:** take unpooled features, remove padding, and restore each image’s actual patch grid. Fit a downstream head. Assuming `sqrt(token_count)` for both dimensions would turn the 32 × 8 label into a scrambled square.
- **Vision-language generation:** pass patch features through a trained connector to a language model. A connector trained with a different encoder may expect different features even when the tensor dimensions match.

### Migrating a SigLIP search index

Load the new tokenizer and image processor with the new weights. Re-encode both the image collection and any cached text prompts. Equal vector widths do not establish a shared coordinate system between checkpoints.

Build the new index separately, compare it on the same query set, and switch the query encoder and index together. Refit any match threshold on the new scores.

---

## 🔗 Related concepts

- [[ViT]] — patch size, position information and attention cost.
- [[Embeddings]] — pooled representations used for nearest-neighbor search.
- [[PaliGemma]] — an example of a downstream generator. PaliGemma 2 retained the earlier SigLIP encoder despite the similar version numbers.

---

## 📚 Primary sources

- [Tschannen et al. — SigLIP 2](https://arxiv.org/abs/2502.14786) — training recipe, NaFlex and evaluation tables.
- [Google Research — SigLIP 2 checkpoints and preprocessing](https://github.com/google-research/big_vision/blob/main/big_vision/configs/proj/image_text/README_siglip2.md)
- [PaliGemma 2 technical report](https://arxiv.org/abs/2412.03555) — downstream encoder choice.
