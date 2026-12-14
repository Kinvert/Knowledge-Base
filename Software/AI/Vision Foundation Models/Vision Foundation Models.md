# Vision Foundation Models

A vision foundation model learns visual features that other tasks can reuse. A single photograph of a workbench might become a search result, a map of individual parts, or the answer to “Which bin holds the washers?” The right starting point depends on **what the next step needs from the image**.

Parent: [[AI]]

---

## 🧭 Map of the field

| Note | What it describes | Question it answers |
|---|---|---|
| [[ViT]] (Vision Transformer) | Encoder architecture | How do pixels become a sequence of features? |
| [[Plain ViT]] (Lucas Beyer and colleagues) | Supervised training baseline | How far can a simple ViT go on ImageNet-1k alone? |
| [[JEPA]] (Joint Embedding Predictive Architecture) | Predictive learning framework | Can an encoder learn from hidden regions without labels or captions? |
| [[SigLIP]] | Image–text training loss and paired encoders | How well does this description match the photograph? |
| [[SigLIP 2]] | Multilingual encoders with additional spatial training | Can the same encoder support search and local features? |
| [[PaliGemma]] | Generative vision-language model | Can the model produce an answer or coordinates instead of a score? |

These names describe different parts of a system. A ViT can serve as the encoder in I-JEPA or SigLIP. PaliGemma starts with the image encoder from SigLIP and connects it to a language model. A ViT trained for one small classification task need not be a foundation model.

---

## 🔍 One photograph, three ways to use it

Suppose a parts catalog has 100,000 photographs and a user asks for “the blue bin with steel washers.”

### Find photographs

Encode each image once with a SigLIP image encoder and store its pooled vector. Encode the query with the paired text encoder and rank images by similarity. No caption needs to be generated for any photograph.

A useful test is to include a **blue bin with screws** and a **red bin with washers**. Both share words with the query. Correctly ranking the desired bin above those near misses tests more than recognizing a workbench.

### Find pixels

A pooled vector has no explicit row or column for the bin. Keep the encoder’s patch features and fit a segmentation head to labeled examples instead. Evaluate the mask against the annotated bin, not against the retrieval ranking.

A patch feature carries information from other patches through attention. Its grid position tells you where it came from, not that it describes only those pixels.

### Answer a question

Give a shortlisted photograph and a question to a model such as PaliGemma. It can generate a bin label that was never in a list of candidate answers. Test the answer against the visible label: a plausible part number with one wrong digit is still wrong.

Search followed by generation is useful here because the expensive question-answering step runs only on the shortlist. If retrieval missed the correct photograph, the second stage cannot read its label.

---

## 🧪 What to keep when adapting a model

| Desired result | Keep from pretraining | Add or change | Useful evaluation |
|---|---|---|---|
| Known part category | Pooled image features | Linear classifier | Per-class recall |
| Text search | Both aligned encoders | Search index | Recall at a chosen shortlist size |
| Part outline | Spatial features | Mask decoder | Intersection over union |
| Distance map | Spatial features | Depth head | Depth error in specified units |
| Bin identifier | Vision encoder, connector and text decoder | Task examples or fine-tuning | Exact string match |

Start with a frozen encoder when testing representation quality. Train only the small task head, then compare against fine-tuning on the same held-out images. Split by physical item or capture session so adjacent frames of the same bin do not inflate the result.

---

## 🔗 Related concepts

- [[Transformer]] — the attention blocks used by many vision encoders and text decoders.
- [[Embeddings]] — why image and text vectors need a shared coordinate system for search.
- [[Image Classification]] — one prediction per image.
- [[Semantic Segmentation]] — one class per pixel.
- [[Depth Estimation]] — a spatial prediction with numerical rather than categorical outputs.
- [[OpenVLA]] — an example of reusing vision-language features to produce robot actions.

---

## 📚 Further reading

- [An Image is Worth 16x16 Words](https://arxiv.org/abs/2010.11929) — transfer from image pretraining.
- [SigLIP 2](https://arxiv.org/abs/2502.14786) — compares retrieval, localization, dense prediction and use inside generative models.
- [PaliGemma](https://arxiv.org/abs/2407.07726) — transfer from an image encoder and a language model to downstream tasks.
