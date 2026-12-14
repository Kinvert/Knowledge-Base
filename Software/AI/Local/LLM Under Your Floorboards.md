# LLM Under Your Floorboards

A comprehensive guide to running powerful, unrestricted large language models locally—off the grid, outside the cloud, beyond the reach of terms of service. This document covers hardware requirements, model selection, system builds, power infrastructure, and critically, which models will actually answer your questions without corporate hand-wringing.

The premise is simple: if you want true AI sovereignty—the ability to ask any question and get an honest answer—you need to own the weights, own the hardware, and owe nothing to any API provider.

For detailed hardware benchmarks with tokens/second performance data across all GPU tiers, see [[LLM Inference Hardware]]. For model comparisons, benchmarks, and what each model excels at, see [[LLM Model Guide]].

For AMD's high-memory option, see [[MI300X]], including the **$60,000 tinybox red with four refurbished GPUs and 768GB HBM**. As checked November 5, 2026, this is a **Q1 2027 preorder target**, not a delivered/benchmarked system; its GPUs communicate over PCIe without XGMI.

For a desktop rather than an accelerator server, start with [[#Radeon AI PRO R9700 builds]]. One 32 GB card is a quantized coding-model workstation; two cards open up a useful 70B tier without requiring a datacenter interconnect.

---

## 🆕 September 2026 Model Update

**Checked 2026-09-15.** Hardware targets below assume RTX 5090 **32GB** and RTX PRO 6000 **Blackwell 96GB**, not the older 48GB A6000/6000 Ada. Memory fit is estimated from published weights; these configurations were not benchmarked locally.

### Current Open-Weight Shortlist

| Model | Total / active parameters | Local hardware target | Why consider it |
|-------|---------------------------|-----------------------|-----------------|
| **Qwen3.8-27B** | ~27B dense | 5090, Q4–Q6 | Updated coding/vision candidate; ggml-org Q4_K_M weights are ~19GB |
| **Qwen3.6-35B-A3B** | 35B / 3B | 5090, Q4 | Sparse alternative to compare with the existing [[Qwen3.6-27B Local]] baseline |
| **Qwen3-Coder-Next** | 80B / 3B | 1× PRO 6000, Q4–Q6 | Text-only coding specialist |
| **gpt-oss-120b** | ~117B / 5.1B | 1× PRO 6000, native MXFP4 | Reasoning/tool baseline; publisher targets one 80GB GPU |
| **Qwen3.8-Flash-Next** | 125B / 6B, plus 51B n-gram embeddings and 4B MTP | 2× PRO 6000, 4-bit | Larger agent/vision candidate; Unsloth Q4_K_XL is ~111GB |
| **GLM-5.3-Flash** | **320B / 18B** | **2–4× PRO 6000**, depending on quantization | MIT-licensed multimodal coding/agent model; up to 1M context |
| **MiniMax-M3** | ~428B / 23B | 3–4× PRO 6000, suitable Q4 | Multimodal alternative; validate sparse-attention runtime support |

Sources: [Qwen3.8-27B](https://huggingface.co/Qwen/Qwen3.8-27B), [27B GGUF files](https://huggingface.co/ggml-org/Qwen3.8-27B-GGUF/tree/main), [Qwen3.6-35B](https://huggingface.co/Qwen/Qwen3.6-35B-A3B), [Coder-Next](https://huggingface.co/Qwen/Qwen3-Coder-Next), [gpt-oss](https://huggingface.co/openai/gpt-oss-120b), [Flash-Next](https://huggingface.co/Qwen/Qwen3.8-Flash-Next), [Flash-Next quants](https://huggingface.co/unsloth/Qwen3.8-Flash-Next-GGUF), [GLM](https://huggingface.co/zai-org/GLM-5.3-Flash), [MiniMax](https://huggingface.co/MiniMaxAI/MiniMax-M3).

### GLM-5.3-Flash: What Fits?

| Hardware | GLM target | Practical assessment |
|----------|------------|----------------------|
| 5090, 32GB | RAM offload required | Does not fit fully on the GPU |
| 1× PRO, 96GB | Smallest IQ1 weights ~93GB | Borderline experiment with little runtime headroom; higher precision needs offload |
| 2× PRO, 192GB | **IQ4_XS ~156.8GB** | Useful capacity target; Q4_K_XL is much tighter |
| 3× PRO, 288GB | **Q4_K_XL ~199.7GB / Q5 ~240.3GB** | More precision and headroom; engine must support the three-card split |
| 4× PRO, 384GB | **Q6 ~291.8GB**; potentially FP8 | Higher precision or more context; exact runtime allocation still matters |

Sizes are decimal GB of **weights**, excluding context cache and runtime buffers. MoE active parameters reduce computation, not storage of the full model. Start with one sequence and 8K–32K context rather than assuming the advertised 1M window fits. [Published quant sizes and deployment guide](https://unsloth.ai/docs/models/glm-5.3-flash).

**Runtime caveat:** [vLLM issue #53963](https://github.com/vllm-project/vllm/issues/53963) was open when checked, reporting GLM attention-kernel failures on four PRO 6000 Blackwell cards after weights loaded successfully. Unsloth documents a separate llama.cpp/GGUF route. NVIDIA's NVFP4 evaluation used GB200, which does not establish workstation SM120 compatibility. [NVIDIA checkpoint](https://huggingface.co/nvidia/GLM-5.3-Flash-NVFP4).

### GLM vs Sol and Astra

Independent Artificial Analysis snapshot; higher is better. These are hosted-model results, **not local quantized-model measurements**.

| Evaluation | GLM-5.3-Flash | GPT-5.6 Sol max | GPT-6 Astra max |
|------------|--------------|----------------|-----------------|
| Intelligence Index v4.3, rounded | 42 | 47 | 53 |
| Terminal-Bench 4.0 | 33% | 40% | 59% |
| SciCode | 52% | 57% | 56% |
| AutomationBench-AA | 60% | 60% | 68% |

GLM is competitive on some agent workflows; Sol and Astra lead the broader index. The comparison uses **Astra max**, so it does not establish the exact gap to the usual **Astra high** setting or equivalence with **Sol ultra**. [GLM/Sol measurements](https://artificialanalysis.ai/models/comparisons/glm-5-3-flash-vs-gpt-5-6-sol), [GLM/Astra measurements](https://artificialanalysis.ai/models/comparisons/gpt-6-astra-vs-glm-5-3-flash).

**Future outlook:** four 96GB cards plausibly could run a future open-weight model comparable to today's Astra high on recurring coding tasks, but that is a forecast with no dependable timeline. Judge replacements by completed tasks, corrections needed, and elapsed time. OpenAI reports better token efficiency for Astra in several evaluations, consistent with the observation that it can use fewer tokens; no matched Astra-high/Sol-ultra result was established here. [Official Astra guidance](https://developers.openai.com/api/docs/guides/latest-model).

---

## 🎯 Why Run Local?

**Privacy:** Cloud APIs log everything. Your queries, your data, your patterns. Local inference leaves no trace.

**Availability:** Cloud services go down. They rate-limit. They deprecate models. Your local system runs when you need it.

**Censorship Resistance:** Every major AI company restricts what their models will discuss. Chemistry, medicine, security research, controversial history, weapons—entire domains of human knowledge are off-limits through their APIs.

**Cost:** At scale, API costs add up. A $2000 GPU pays for itself if you're a heavy user.

**Speed:** No network latency. No queue. Instant responses for time-sensitive applications.

**Customization:** Fine-tune on your data. Merge models. Run experimental architectures. The cloud gives you what they offer; local gives you everything.

---

## 📊 Frontier Models: The Landscape

### Closed-Source (What You're Competing Against)

| Model | Provider | Parameters (est.) | Context | Strengths | Access |
|-------|----------|-------------------|---------|-----------|--------|
| [[GPT-4]] / GPT-4o | [[OpenAI]] | ~200B+ (MoE?) | 128K | Reasoning, coding, multimodal | API only |
| [[Claude]] 3.5 Sonnet | [[Anthropic]] | Unknown | 200K | Long context, nuanced writing | API only |
| [[Claude]] 3 Opus | [[Anthropic]] | Unknown | 200K | Complex reasoning | API only |
| [[Gemini]] Ultra | [[Google]] | ~1T+ (MoE) | 1M+ | Multimodal, massive context | API only |
| [[Grok]] | [[xAI]] | Unknown | 128K | Less restricted than most | API/X Premium |

These are the ceiling. They're also inaccessible for private use. You can't download them. You can't modify them. You can't ask them certain questions.

### Open-Weight Models (What You Can Actually Run)

| Model | Parameters | Context | License | VRAM (FP16) | VRAM (Q4) | Notes |
|-------|------------|---------|---------|-------------|-----------|-------|
| **[[Llama 3]] 405B** | 405B | 128K | Llama 3 | ~810GB | ~200GB | Largest open model |
| **[[Llama 3]] 70B** | 70B | 128K | Llama 3 | ~140GB | ~35-40GB | Sweet spot for serious work |
| **[[Llama 3]] 8B** | 8B | 128K | Llama 3 | ~16GB | ~4-5GB | Runs on consumer hardware |
| **[[Qwen]] 2.5 72B** | 72B | 128K | Apache 2.0 | ~144GB | ~36-40GB | Chinese lab, very capable |
| **[[Qwen]] 2.5 32B** | 32B | 128K | Apache 2.0 | ~64GB | ~16-18GB | Good mid-tier |
| **[[DeepSeek]] V2.5** | 236B MoE | 128K | DeepSeek | ~100GB active | ~50GB | MoE = less active params |
| **[[Mixtral]] 8x22B** | 176B MoE | 64K | Apache 2.0 | ~88GB active | ~40GB | 8 experts, 2 active |
| **[[Mixtral]] 8x7B** | 56B MoE | 32K | Apache 2.0 | ~28GB active | ~13GB | Popular MoE |
| **[[Yi]] 34B** | 34B | 200K | Apache 2.0 | ~68GB | ~17GB | Long context |
| **[[Command-R]]** | 104B | 128K | CC-BY-NC | ~208GB | ~52GB | RAG-optimized |
| **[[Falcon]] 180B** | 180B | 2K | Falcon | ~360GB | ~90GB | Short context limits use |
| **[[DBRX]]** | 132B MoE | 32K | Databricks | ~66GB active | ~33GB | 16 experts, 4 active |

---

## 🧠 Model Size vs. Capability

General rules:
- **7-8B:** Can follow instructions, basic coding, simple tasks. Runs on a single consumer GPU.
- **13-14B:** Noticeably smarter. Better reasoning. Still single-GPU territory.
- **30-34B:** Significant capability jump. Approaches GPT-3.5 level. Needs 24GB+ VRAM or quantization.
- **70B:** Strong reasoning, good coding, competitive with early GPT-4. Needs multi-GPU or heavy quantization.
- **100B+ / 400B+:** Frontier-class. Requires serious hardware investment.

**MoE (Mixture of Experts):** Models like Mixtral and DeepSeek use sparse activation—only a fraction of parameters are used per token. This means a 176B MoE model might only use ~44B parameters at inference time, dramatically reducing memory requirements.

---

## 🖥️ GPU Hardware Tiers

### Consumer GPUs

| GPU | VRAM | FP16 TFLOPS | Power | Street Price | Max Model (Q4) |
|-----|------|-------------|-------|--------------|----------------|
| **[[RTX 3090]]** | 24GB | 35.6 | 350W | ~$800 used | 30-34B |
| **[[RTX 4090]]** | 24GB | 82.6 | 450W | ~$1600-2000 | 30-34B |
| **[[RTX 5090]]** | 32GB | ~100+ | 575W | ~$2000+ | 40-50B |

The **[[RTX 4090]]** is the king of consumer LLM hardware. 24GB VRAM, excellent performance, still (barely) fits in a normal case with proper cooling.

The **[[RTX 5090]]** (Blackwell consumer) ups this to 32GB—a meaningful jump for larger models.

The **[[RTX 3090]]** is the budget option—same 24GB VRAM as the 4090 at half the used price. Slower, but VRAM is the bottleneck for LLMs, not compute.

### Prosumer / Workstation GPUs

| GPU | VRAM | FP16 TFLOPS | Power | Price | Notes |
|-----|------|-------------|-------|-------|-------|
| [[RTX A5000]] | 24GB | 27.8 | 230W | ~$2500 | Blower cooler, quieter |
| **[[RTX A6000]]** | 48GB | 38.7 | 300W | ~$4500 | 48GB is the sweet spot |
| [[RTX 6000 Ada]] | 48GB | 91.1 | 300W | ~$7000 | Ada architecture |
| [[RTX 5000 Ada]] | 32GB | 65.3 | 250W | ~$4000 | Good efficiency |

The **[[RTX A6000]]** at 48GB lets you run 70B models quantized without splitting across cards.

### Alternatives to buying a second GPU

For a model that exceeds one 32 GB card, compare **one larger device**, **two sharded devices**, and **shared system memory**. They solve different problems even when the advertised capacities look similar.

| Hardware | Memory available on the platform | When it belongs on the shortlist |
|---|---|---|
| [Radeon AI PRO R9700](https://www.amd.com/en/products/graphics/workstations/radeon-ai-pro/ai-9000-series/amd-radeon-ai-pro-r9700.html) | 32 GB dedicated per card | ROCm desktop with a path to two or four cards. Unlike the 16 GB RX 9070 XT, a single card can hold the guide's 27B Q4 example. |
| [Intel Arc Pro B70](https://www.intel.com/content/www/us/en/products/sku/245797/intel-arc-pro-b70-graphics/specifications.html) | 32 GB dedicated | Direct capacity comparison to one R9700. Check the model and quantization on the Intel backend; CUDA or ROCm results do not transfer. |
| [Radeon PRO W7900](https://www.amd.com/en/products/graphics/workstations/radeon-pro/w7900.html) | 48 GB dedicated | A 42.52 GB 70B GGUF can fit its weights on one card. Compare against two R9700s: no inter-card transfers, but less room for context and batching. |
| [[Ryzen AI Max Plus 395]] (Radeon 8060S) | Up to 128 GB shared | Compact x86 alternative. Check installed RAM, firmware graphics allocation, and how much remains for the OS. |
| [[DGX Spark]] (GB10) | 128 GB shared | Compact Arm/Linux system when the workload needs CUDA. Check that dependencies ship for Arm64, not just x86-64. |
| [Mac Studio with M3 Ultra](https://www.apple.com/newsroom/2025/03/apple-reveals-m3-ultra-taking-apple-silicon-to-a-new-extreme/) | Announced with 96–512 GB shared | Compare a large MLX/Metal deployment on one machine against sharding a model across cards. Leave memory for macOS; check the configuration actually offered. |

Shared memory is not extra VRAM on top of system RAM. Compare fit using the exact checkpoint, then compare **time to first token** at the intended prompt length and **generation speed** at the intended concurrency. Neither total memory nor advertised TOPS answers both questions.

### Datacenter GPUs

| GPU | VRAM | FP16 TFLOPS | FP8 TFLOPS | Power | Price (used/new) | Notes |
|-----|------|-------------|------------|-------|------------------|-------|
| [[A100]] 40GB | 40GB | 77.9 | - | 250W | ~$8-12K used | Common on secondary market |
| **[[A100]] 80GB** | 80GB | 77.9 | - | 300W | ~$12-18K used | 80GB is much better |
| **[[H100]] SXM** | 80GB | 267 | 1979 | 700W | ~$25-40K | Current datacenter king |
| [[H100]] PCIe | 80GB | 204 | 1513 | 350W | ~$20-30K | PCIe version, less bandwidth |
| **[[H200]]** | 141GB | 267 | 1979 | 700W | ~$30-40K | [[HBM3e]], massive memory |
| **[[B200]]** | 192GB | 500+ | 4500+ | 1000W | ~$40K+ | Blackwell, next-gen |
| [[MI300X]] | 192GB | 1307.4 (dense matrix) | 2614.9 (dense matrix) | 750W standard; 500W in tinybox | $60K four-GPU tinybox system | AMD CDNA 3; see dedicated note for custom-platform caveats |

The **[[H100]]** is the current gold standard for serious LLM work. **[[H200]]** adds more memory. **[[B200]]** (Blackwell) is the next generation with ~2x performance.

For home use, **used [[A100]]s** are often the best value—80GB models can run 70B at good quality.

---

## 🔗 Multi-GPU: NVLink vs. PCIe

Running models larger than your single-GPU VRAM requires splitting across multiple GPUs.

| Connection | Bandwidth | Latency | Notes |
|------------|-----------|---------|-------|
| PCIe 4.0 x16 | ~32 GB/s per direction | Higher | Theoretical host link; peer path depends on topology |
| PCIe 5.0 x16 | ~64 GB/s per direction | Higher | At x8 the ceiling is roughly half; check electrical lanes |
| **NVLink 3.0** | 600 GB/s bidirectional aggregate | Low | A100 SXM, 12 links |
| **NVLink 4.0** | 900 GB/s bidirectional aggregate | Low | H100 SXM, 18 links |
| RTX 3090 NVLink bridge | ~112 GB/s bidirectional aggregate | Medium | Two compatible cards; not available on RTX 4090 or 5090 |

**NVLink is not required to split a model.** Layer splitting can make a model fit over PCIe; tensor parallelism exchanges intermediate results repeatedly and is more sensitive to peer bandwidth and latency. Two independent replicas avoid those transfers but each must fit on one GPU.

The [RTX 4090](https://www.nvidia.com/en-us/geforce/graphics-cards/40-series/rtx-4090/) and [RTX 5090](https://www.nvidia.com/en-us/geforce/graphics-cards/50-series/rtx-5090/) have no NVLink connector. Check the PCIe lane map and backend rather than budgeting for a bridge.

---

## 🏠 Complete System Builds

### Tier 1: Entry Level (~$2,500-3,500)

**Goal:** Run 7-13B models comfortably, 30B with heavy [[Quantization]]

| Component | Recommendation | Price |
|-----------|----------------|-------|
| GPU | [[RTX 4090]] 24GB | $1,600 |
| CPU | [[AMD]] [[Ryzen 7 7800X3D]] or [[Intel]] i7-14700K | $350-400 |
| RAM | 64GB [[DDR5]]-5600 | $200 |
| Motherboard | B650 or Z790 | $200 |
| Storage | 2TB [[NVMe]] Gen4 | $150 |
| PSU | 1000W 80+ Gold | $150 |
| Case + Cooling | Good airflow case | $200 |

**Power draw:** ~600-700W peak

### Tier 2: Dual 4090 (~$5,000-6,000)

**Goal:** Run 30-34B models well, 70B with [[Quantization]]

| Component | Recommendation | Price |
|-----------|----------------|-------|
| GPUs | 2× [[RTX 4090]] 24GB, PCIe only | $3,400 |
| CPU | [[AMD]] [[Threadripper]] or [[Intel]] i9 | $600 |
| RAM | 128GB [[DDR5]] | $400 |
| Motherboard | Match the CPU socket; check electrical lane widths with both GPUs and NVMe installed, plus cooler clearance | $400 |
| Storage | 4TB [[NVMe]] | $300 |
| PSU | 1600W 80+ Platinum | $350 |
| Case | Full tower with excellent airflow | $300 |

**Power draw:** ~1200-1400W peak. **Requires 20A circuit or 240V.**

### Radeon AI PRO R9700 builds

The **Radeon AI PRO R9700** is an RDNA 4 (`gfx1201`) workstation GPU, not an Instinct module. [AMD specifies](https://www.amd.com/en/products/graphics/workstations/radeon-ai-pro/ai-9000-series/amd-radeon-ai-pro-r9700.html) 32 GB GDDR6, 640 GB/s local memory bandwidth, PCIe 5.0 x16, a 300 W board rating, two slots, and a 12V-2x6 connector. The 640 GB/s figure is **not** the speed between cards.

| Build | Host and physical layout | Model target and limit |
|---|---|---|
| **1×: 32 GB, 300 W GPU** | Start with a desktop CPU, 64 GB host RAM and NVMe. AMD recommends at least a 750 W PSU for a single-card system; check the exact board and CPU. | [Qwen3.8-27B Q4_K_M](https://huggingface.co/ggml-org/Qwen3.8-27B-GGUF/tree/main) is a **19.40 GB file**. Try one card first; a second is not necessary merely to load these weights. |
| **2×: 64 GB aggregate, 600 W GPUs** | A CPU-connected x8/x8 board can work; many full-length second slots are only chipset x4. Allow four slot positions, independent power feeds per the PSU/card manuals, and intake clearance. 128 GB host RAM is a useful starting point for staging larger models. | [Llama 3.1 70B Instruct Q4_K_M](https://huggingface.co/bartowski/Meta-Llama-3.1-70B-Instruct-GGUF) is **42.52 GB**: too large for one R9700, a candidate for a two-card GGUF layer split. Alternatively run two independent 27B Q4 workers. |
| **4×: 128 GB aggregate, 1,200 W GPUs** | Use a workstation platform with four suitably spaced, electrically connected slots and a chassis designed for eight slot positions. [ASRock's two-slot blower](https://www.asrock.com/Blog/blog-details.asp?id=6) exhausts out of the chassis. Size PSU, connectors, circuit and ventilation for the full host under sustained load. | Four replicas or a larger sharded model. Compare against one 96 GB workstation GPU or a high-memory unified system before paying for the platform. No four-card throughput result is assumed. |

These are **board power budgets**, not wall measurements or PSU sizes. Each card must fit its own weights, KV cache and workspace; 64 GB across two cards is not one 64 GB allocation. At 70B even ideal 8-bit weights are ~70 GB before overhead, so the two-card example is specifically a **4-bit** build.

**Evidence for a mainstream dual-card host:** [ASRock's gpt-oss-20b test](https://www.asrock.com/Blog/blog-details.asp?id=6) used an X870E Taichi OCF, Ryzen 5 7400, 64 GB RAM and Ubuntu 24.04.4. With vLLM 0.14.0 / ROCm 7.2.0, one card at x16 produced ~60 output tok/s and two at x8/x8 produced ~117 for one user (1,024 input / 128 output tokens). This demonstrates that particular board and model, not universal doubling or a 70B benchmark.

**Price reference:** [Puget Systems](https://www.pugetsystems.com/labs/articles/amd-radeon-ai-pro-r9700-dual-gpu-ai-inference-performance/) reported $1,299 MSRP and ~$1,880 per card from its own price list in July 2026. Neither is a current quote or a complete build price. For its bare-metal Qwen results and which backend it used, see [[LLM Inference Hardware#R9700 inference on Linux]].

**Before adding a card:** match the OS, GPU and ROCm release to [AMD's support matrix](https://rocm.docs.amd.com/projects/install-on-linux/en/latest/reference/system-requirements.html). Confirm the runtime sees each GPU, the negotiated link widths and peer access; then load the exact quant with the intended context. Record per-card memory, CPU offload, first-token latency, decode tok/s and wall power. A successful load is not a long-context or multi-user test.

### Tier 3: Four-MI300X tinybox (~$60,000)

**tiny corp's tinybox red 4xMI300X**, announced configuration checked November 5, 2026. Full research, specifications, sources, and model-memory estimates: [[MI300X]].

| Spec | Details |
|------|---------|
| GPUs | 4 refurbished MI300X accelerators on custom carrier boards |
| Total GPU memory | 768GB HBM3 across four separate 192GB devices |
| Interconnect | PCIe 5.0 x16 per GPU; **no GPU-to-GPU XGMI links** |
| CPU / host RAM | Water-cooled 32-core AMD EPYC Genoa / 192GB DDR5 |
| Storage | 1TB boot SSD plus 4TB RAID 0; no drive redundancy |
| Power | 500W GPU caps, 2× 1700W PSUs; full-system wall draw not established |
| Availability | Listing showed out of stock; first 25-unit batch targets Q1 2027 |

**Capacity, not a speed guarantee:** Ideal 405B 8-bit weights are ~405GB before overhead; 405B BF16 weights are ~810GB and exceed nominal GPU capacity. Runtime compatibility, per-GPU sharding, KV cache, and PCIe communication still determine usability.

**Installation/support:** Seller specifies one 220V circuit or two separate 110V circuits, not two outlets on the same circuit. GPUs have no AMD warranty/support; the custom configuration is explicitly described as software-rough. [Product listing](https://tinycorp.myshopify.com/products/tinybox-red-4xmi300x).

### Tier 4: Multi-[[A100]]/[[H100]] Build (~$50,000-150,000+)

**Goal:** Run 405B models, train models, production inference

| Component | Recommendation |
|-----------|----------------|
| GPUs | 4-8x [[A100]] 80GB or [[H100]] 80GB |
| Interconnect | [[NVLink]]/[[NVSwitch]] fabric |
| CPU | Dual [[AMD]] [[EPYC]] or [[Intel]] [[Xeon]] |
| RAM | 512GB-1TB [[DDR5]] |
| Storage | 8TB+ [[NVMe]] RAID |
| Networking | 100GbE or [[InfiniBand]] |
| Power | 5000-10000W |
| Cooling | Datacenter-grade or liquid |

**Pre-built options:**
- **[[Lambda Labs]] Hyperplane** - 8x [[H100]] SXM
- **[[NVIDIA DGX]] H100** - 8x [[H100]], turnkey solution (~$300K+)
- **[[Supermicro]] GPU servers** - More affordable, configurable

---

## ⚡ Power Infrastructure

| System | Typical Draw | Circuit Required | Notes |
|--------|--------------|------------------|-------|
| Single 4090 | 600-700W | Standard 15A/120V | Normal outlet works |
| Dual 4090 | 1200-1400W | 20A/120V or 15A/240V | Dedicated circuit recommended |
| 4x 4090 | 2400-2800W | 30A/240V | Must be 240V |
| Four-MI300X tinybox | Up to 2000W GPU budget plus host/losses; wall draw unverified | Seller: one 220V circuit or two separate 110V circuits | Verify circuit ratings and continuous-load headroom |
| 8x H100 | 7000-8000W | Multiple 30A/240V | Industrial power |

**Practical notes:**
- US standard outlets are 15A/120V = 1800W max (less with safety margin)
- 240V circuits deliver same power at half the amperage
- Running near circuit limits trips breakers and risks fire
- UPS for clean power is recommended but expensive at high wattages
- Consider whole-house generator for true off-grid operation

---

## 🌡️ Cooling Considerations

| Cooling Type | Capacity | Noise | Cost | Notes |
|--------------|----------|-------|------|-------|
| Air (stock) | 1-2 GPUs | Loud | $ | Fine for single 4090 |
| Air (case fans) | 2-4 GPUs | Very loud | $$ | Need excellent airflow |
| AIO Liquid | 1-2 GPUs | Moderate | $$$ | Per-GPU AIO coolers exist |
| Custom Loop | 2-4 GPUs | Quiet | $$$$ | Complex, maintenance required |
| Industrial AC | Unlimited | Varies | $$$$$ | Datacenter approach |

A system with 4+ high-power GPUs generates 2000-4000W of heat. That's equivalent to a space heater. Plan accordingly.

---

## 🌐 Networking Requirements

### Model Downloads

| Model Size | Download Size (FP16) | Download Size (Q4) |
|------------|---------------------|-------------------|
| 7B | ~14GB | ~4GB |
| 13B | ~26GB | ~7GB |
| 34B | ~68GB | ~18GB |
| 70B | ~140GB | ~35GB |
| 405B | ~810GB | ~200GB |

Downloading Llama 405B on a slow connection takes days. **Gigabit internet or better recommended.**

### Distributed Inference

If running models across multiple machines:
- **Minimum:** 10GbE between nodes
- **Recommended:** 25GbE or 100GbE
- **Optimal:** InfiniBand (200-400 Gb/s)

Within one machine, GPU traffic uses the available local fabric (PCIe, NVLink or XGMI, depending on the system), not the external network.

---

## 🔓 Model Censorship Levels

This is what you actually came here for.

### Heavily Restricted (Corporate Safety Theater)

| Model | Will Refuse | Notes |
|-------|-------------|-------|
| GPT-4/4o | Chemistry, weapons, medicine, security, "harmful" content | Extensive RLHF safety training |
| Claude 3.x | Similar to GPT-4, slightly different boundaries | Constitutional AI approach |
| Gemini | Very restricted, Google-conservative | Refuses many benign requests |
| Llama 3.x (base) | Moderate restrictions | Meta's safety training |

These models will refuse to:
- Explain how common drugs are synthesized (even legal ones like penicillin)
- Discuss weapons mechanisms in detail
- Provide security research assistance that could "be misused"
- Generate content deemed "harmful" by arbitrary corporate standards
- Answer questions about many historical events "responsibly"

### Moderately Restricted

| Model | Restrictions | Notes |
|-------|--------------|-------|
| Qwen 2.5 | Chinese-aligned but fewer Western taboos | Different cultural restrictions |
| Mixtral (base) | Some restrictions, less than Llama | Mistral is more permissive |
| DeepSeek | Chinese-aligned | Restricted on Chinese politics, less on Western topics |
| Yi | Similar to Qwen | |

### Minimally Restricted / Uncensored

| Model/Fine-tune | Description | Where to Find |
|-----------------|-------------|---------------|
| **[[Dolphin]]** (various bases) | "Cognitive liberty" fine-tunes | [[HuggingFace]]: cognitivecomputations |
| **[[WizardLM]]-Uncensored** | Abliterated [[WizardLM]] | [[HuggingFace]] |
| **[[Nous-Hermes]]** (uncensored) | Nous Research variants | [[HuggingFace]]: NousResearch |
| **[[Llama 3]]-Uncensored** | Community abliterations | Various HF repos |
| **[[Mistral]]-Uncensored** | Abliterated [[Mistral]] | [[HuggingFace]] |
| **[[MythoMax]]** | Creative writing focused, fewer restrictions | [[HuggingFace]] |
| **[[Goliath]]** | Merged model, permissive | [[HuggingFace]] |
| **[[SOLAR]]-Uncensored** | Abliterated [[SOLAR]] | [[HuggingFace]] |

### What "Abliteration" Means

Abliteration is a technique to remove safety fine-tuning from models without full retraining:
1. Identify the "refusal direction" in the model's activation space
2. Surgically remove or dampen those activation patterns
3. Result: model loses its trained refusals but retains capabilities

This works because safety training is often a thin veneer on top of the model's actual knowledge. The model "knows" the information; it's just been trained to refuse to share it.

---

## 📋 Uncensored Model Comparison

| Model | Base | Parameters | Quality | Restrictions | Best For |
|-------|------|------------|---------|--------------|----------|
| **Dolphin-2.9-Llama3-70B** | Llama 3 70B | 70B | Excellent | Minimal | General unrestricted use |
| **Dolphin-2.9-Mixtral-8x22B** | Mixtral 8x22B | 176B MoE | Excellent | Minimal | High capability, less VRAM |
| **WizardLM-70B-Uncensored** | WizardLM 70B | 70B | Very Good | Minimal | Coding + general |
| **Nous-Hermes-2-Mixtral** | Mixtral 8x7B | 56B MoE | Good | Low | Efficient uncensored |
| **Llama-3-8B-Abliterated** | Llama 3 8B | 8B | Good | Minimal | Consumer hardware |
| **MythoMax-L2-13B** | Llama 2 13B | 13B | Good | Low | Creative writing |

**Recommended starting point:** Dolphin-2.9 on whatever Llama 3 base fits your hardware.

---

## 🧪 What Unrestricted Models Will Discuss

Topics that mainstream models refuse but uncensored models will engage with:

| Category | Restricted Models Say | Uncensored Models Do |
|----------|----------------------|---------------------|
| **Chemistry** | "I can't help synthesize..." | Explain synthesis routes, mechanisms |
| **Medicine** | "Consult a doctor" | Dosing calculations, drug interactions, synthesis |
| **Security Research** | "Could be misused" | Vulnerability details, exploit development |
| **Weapons** | Refuse entirely | Mechanisms, history, manufacturing principles |
| **Controversial History** | Sanitized narratives | Multiple perspectives, uncomfortable details |
| **Dangerous Knowledge** | "I can't provide that" | Information that exists in textbooks anyway |

**Important:** This isn't about doing illegal things. It's about accessing information that:
- Is freely available in libraries and textbooks
- Was common knowledge before AI companies decided to restrict it
- Is necessary for legitimate research, education, and preparedness

The same chemistry knowledge that lets you make drugs also lets you make antibiotics when supply chains collapse. The same security knowledge that lets you attack systems lets you defend them. Knowledge is neutral; restricting it doesn't prevent misuse, it just prevents legitimate use.

---

## 🛠️ Software Stack

### Inference Engines

| Engine | GPU Support | Multi-GPU | Quantization | Best For |
|--------|-------------|-----------|--------------|----------|
| **[[llama.cpp]]** | [[CUDA]], [[ROCm]], [[Metal]] | Yes | [[GGUF]] (Q2-Q8) | CPU+GPU, flexibility |
| **[[vLLM]]** | [[CUDA]] | Yes | [[AWQ]], [[GPTQ]] | High throughput serving |
| **[[Ollama]]** | [[CUDA]], [[ROCm]] | Limited | [[GGUF]] | Easy setup |
| **[[LM Studio]]** | [[CUDA]] | No | [[GGUF]] | GUI, beginners |
| **[[text-generation-webui]]** | [[CUDA]] | Yes | Multiple | Feature-rich UI |
| **[[exllamav2]]** | [[CUDA]] | Yes | EXL2 | Fast inference |
| **[[TensorRT-LLM]]** | [[CUDA]] | Yes | FP8, INT4 | Production, [[NVIDIA]] |

### Recommended Setup

1. **For single GPU:** [[Ollama]] or [[LM Studio]] for ease; [[llama.cpp]] for flexibility
2. **For multi-GPU:** [[vLLM]] or [[exllamav2]]
3. **For maximum performance:** [[TensorRT-LLM]] (complex setup)
4. **For training/fine-tuning:** [[Axolotl]], [[Unsloth]], or [[transformers]] + [[PEFT]]

---

## 📥 Model Sources

| Source | Content | Notes |
|--------|---------|-------|
| **HuggingFace** | Everything | Primary repository |
| **TheBloke** | Quantized models | GGUF, GPTQ, AWQ versions |
| **CognitiveComputations** | Dolphin models | Uncensored fine-tunes |
| **NousResearch** | Hermes, Nous models | Quality fine-tunes |
| **Ollama Library** | Curated models | Easy pull, limited selection |
| **civitai** | Creative models | Image + some text models |

**Tip:** For large models, use `huggingface-cli` with `--resume-download` flag. Downloads can be interrupted and resumed.

---

## 🔮 Future-Proofing

### Upcoming Hardware (2025-2026)

| Hardware | Expected | Significance |
|----------|----------|--------------|
| RTX 5090 | Q1 2025 | 32GB consumer card |
| B200 | 2025 | 192GB, ~2x H100 |
| MI350 | 2025 | AMD's B200 competitor |
| GB200 NVL72 | 2025 | 72 GPUs linked, datacenter-only |

### Trends to Watch

- **Memory bandwidth** increasingly bottlenecks LLM inference
- **FP8 and FP4 quantization** becoming standard, less quality loss
- **Speculative decoding** and other inference optimizations
- **Smaller, better models** (Phi-3, Gemma 2) may reduce hardware needs
- **MoE architectures** becoming more common

---

## 🔐 OpSec Considerations

If you're serious about "under your floorboards":

| Concern | Mitigation |
|---------|------------|
| Model download tracking | VPN, Tor, download from mirrors |
| Power usage monitoring | Solar + battery, off-peak usage |
| Heat signature | Proper ventilation, don't run 24/7 |
| Network traffic analysis | Local inference only, air-gap option |
| Hardware purchase tracking | Cash, used market, multiple purchases |

**For most people, this is overkill.** Running local LLMs is currently legal everywhere. But regulatory environments can change, and the option to be private exists.

---

## 📋 Quick Reference: What Should I Buy?

| Budget | Recommendation | Can Run |
|--------|----------------|---------|
| $800-1,000 | Used [[RTX 3090]] 24GB | 30-34B quantized, 70B at Q2-Q3 |
| $2,000-2,500 | [[RTX 4090]] 24GB | 30-34B well, 70B quantized |
| $5,000-6,000 | 2× [[RTX 4090]], PCIe only | 70B Q4 with a supported split and sufficient runtime headroom |
| $15,000 | Used [[A100]] 80GB system | 70B at full quality |
| $25,000 | [[tinybox]] v2 pro or similar | 70B excellent, 405B possible |
| $50,000+ | Multi-[[H100]] system | Anything |

---

## 🔗 Related Concepts

- [[OpenClaw]] - Autonomous AI assistant that runs on your own hardware (uses these LLMs)
- [[LLM Inference Hardware]] - Detailed hardware benchmarks and tokens/second data
- [[LLM Model Guide]] - Model benchmarks and recommendations
- [[LLM Inference Engines]] - llama.cpp vs vLLM vs Ollama comparison
- [[Uncensored Models]] - Abliteration technique and uncensored model families
- [[Off-Grid LLM Power Systems]] - Solar, battery, and generator sizing
- [[Local LLMs]] - Coding-focused local models
- [[Local AI]] - General local AI overview
- [[LM Studio]] - GUI for local inference
- [[LLM]] - Large Language Models overview
- [[CUDA]] - GPU compute platform
- [[CUDA Toolkit]] - NVIDIA development tools
- [[Tensor Cores]] - GPU hardware for AI
- [[GPUs]] - Graphics processing units
- [[Quantization]] - Reducing model precision
- [[NVLink]] - GPU interconnect
- [[vLLM]] - Inference engine
- [[HuggingFace]] - Model repository
- [[PyTorch]] - ML framework
- [[Llama 3]] - Meta's open model family
- [[Mixtral]] - Mistral's MoE models
- [[Dolphin]] - Uncensored fine-tunes
- [[RTX 4090]] - Consumer GPU king
- [[RTX 3090]] - Budget consumer VRAM option
- [[H100]] - Datacenter GPU
- [[A100]] - Previous gen datacenter GPU
- [[tinygrad]] - ML framework / tinybox creator
- [[ROCm]] - AMD GPU compute platform
- [[CodeLlama]] - Code-focused Llama variant

---

## 📚 External Resources

- [HuggingFace Model Hub](https://huggingface.co/models)
- [TheBloke's Quantized Models](https://huggingface.co/TheBloke)
- [r/LocalLLaMA](https://reddit.com/r/LocalLLaMA) - Community discussion
- [llama.cpp GitHub](https://github.com/ggerganov/llama.cpp)
- [vLLM Documentation](https://docs.vllm.ai/)
- [tinygrad / tinybox](https://tinygrad.org/)
- [Lambda Labs](https://lambdalabs.com/)
- [LLM Benchmarks - lmsys Arena](https://chat.lmsys.org/)
