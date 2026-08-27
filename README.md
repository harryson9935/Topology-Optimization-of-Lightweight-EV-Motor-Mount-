# Topology Optimization of Lightweight EV Motor Mount

**Self Project | May 2025 – July 2025**

## Overview

This project focused on the **design and structural optimization of an electric vehicle (EV) motor mounting bracket** with the objective of reducing weight while maintaining sufficient structural strength, stiffness, and safety under operating loads.

A CAD-based motor mount design was developed and evaluated using **static Finite Element Analysis (FEA)** to identify critical stress and deformation regions. Based on the structural response, **topology optimization** was applied to remove material from low-load regions while preserving structurally important load paths.

The optimized design demonstrated the potential for approximately **20–30% weight reduction** while maintaining the required strength and safety constraints.

The project demonstrates an engineering workflow combining:

* Computer-Aided Design (CAD)
* Finite Element Analysis (FEA)
* Static structural analysis
* Stress and deformation analysis
* Topology optimization
* Lightweight component design
* Factor of safety evaluation

---

## Objective

The primary objective was to design a lightweight EV motor mounting bracket that satisfies structural and safety requirements under expected operating loads.

The project aimed to:

1. Develop a suitable motor mounting bracket geometry.
2. Identify critical load-bearing regions.
3. Perform static structural FEA.
4. Analyze stress and deformation distribution.
5. Identify low-load regions suitable for material removal.
6. Apply topology optimization to reduce unnecessary material.
7. Maintain adequate structural stiffness.
8. Maintain the required factor of safety.
9. Compare the original and optimized designs.
10. Develop a lightweight design suitable for potential EV applications.

---

## Design Problem

An EV motor mount must support the motor and transfer operational loads to the vehicle structure while resisting deformation and failure.

At the same time, excessive material increases:

* Component mass
* Vehicle weight
* Material usage
* Manufacturing cost

The design therefore involves a fundamental engineering trade-off:

```text
                Structural Strength
                       ↑
                       |
                       |
                       |      Optimal Design
                       |          ●
                       |
                       |
                       └──────────────────→
                              Weight
```

The goal is not simply to minimize weight, but to remove material **without compromising structural performance**.

---

## Engineering Workflow

The overall design workflow followed:

```text
Design Requirements
        ↓
CAD Modeling
        ↓
Material & Boundary Conditions
        ↓
Static Structural FEA
        ↓
Stress / Deformation Analysis
        ↓
Identify Low-Load Regions
        ↓
Topology Optimization
        ↓
Optimized Geometry
        ↓
Validation FEA
        ↓
Weight & Structural Comparison
```

---

## CAD Design

The initial motor mounting bracket was developed using CAD based on the expected mounting interfaces and loading conditions.

The CAD model incorporated:

* Motor mounting locations
* Vehicle/frame mounting interfaces
* Bolt-hole locations
* Structural support regions
* Load-bearing surfaces
* Appropriate geometric constraints

The initial design was intentionally developed with sufficient material to establish a baseline structural configuration before optimization.

A simplified representation is:

```text
Motor
  │
  │ Motor Loads
  ↓
┌──────────────────────┐
│    Motor Mount       │
│      Bracket         │
└─────────┬────────────┘
          │
          ↓
     Vehicle Frame
```

---

## Material Definition

The material properties required for structural FEA were assigned to the CAD model.

Typical structural properties considered include:

| Property          | Description                  |
| ----------------- | ---------------------------- |
| Young's Modulus   | Elastic stiffness            |
| Poisson's Ratio   | Lateral deformation behavior |
| Density           | Used for weight calculation  |
| Yield Strength    | Used for safety evaluation   |
| Ultimate Strength | Failure reference            |

The selected material and its properties were incorporated into the FEA model according to the design assumptions.

---

## Static Structural FEA

A static structural analysis was performed to determine how the motor mount responds to applied operating loads.

The analysis evaluated:

* Von Mises stress
* Total deformation
* Principal stresses
* Load distribution
* Structural stiffness
* Factor of safety

The general structural equilibrium equation can be expressed as:

$$
[K]\{u\}=\{F\}
$$

where:

* \([K]\) = global stiffness matrix
* \(\{u\}\) = displacement vector
* \(\{F\}\) = applied force vector

The solution provides the displacement field from which stresses and strains can be calculated.

---

## Boundary Conditions

Appropriate boundary conditions were applied to represent the mounting configuration.

Typical constraints include:

```text
Mounting Interface
       ↓
Fixed / Constrained
       │
       ↓
Motor Mount Bracket
       ↑
       │
Operating Loads
```

The mounting interfaces were constrained to represent their connection with the vehicle frame, while operational forces were applied at the relevant motor mounting locations.

The boundary conditions were selected to approximate realistic load transfer through the bracket.

---

## Loading Conditions

The structural model considered representative operating loads acting on the motor mount.

Potential loading components include:

* Motor weight
* Acceleration loads
* Torque reaction
* Braking-related loads
* Vertical loads
* Transverse loads
* Combined operational loading

The applied loads were used to identify critical structural regions and evaluate the initial design.

---

## Stress Analysis

The FEA results were used to identify areas experiencing high stress.

A typical stress distribution can be interpreted as:

```text
High Stress
    ↓
Mounting / Load Transfer Regions
        │
        ↓
Intermediate Stress
        │
        ↓
Low Stress
    ↓
Potential Material Removal
```

High-stress regions generally represent important load paths and should be retained during topology optimization.

Low-stress regions may provide opportunities for material removal.

---

## Von Mises Stress

Von Mises stress was used as a primary criterion for evaluating structural safety under combined loading.

The Von Mises equivalent stress is derived from the stress state and can be compared with the material yield strength.

A simplified safety condition is:

$$
\sigma_{VM} < \sigma_{yield}
$$

where:

* \(\sigma_{VM}\) = Von Mises stress
* \(\sigma_{yield}\) = material yield strength

Maintaining this condition helps ensure that the component remains within the elastic range under the defined loading conditions.

---

## Deformation Analysis

Total deformation was evaluated to determine whether the bracket maintains adequate stiffness.

A lightweight design must not only avoid failure but also limit excessive deformation that could:

* Affect motor alignment
* Increase vibration
* Affect mounting interfaces
* Reduce component reliability

The design therefore considers both:

$$
Strength + Stiffness
$$

rather than weight reduction alone.

---

## Factor of Safety

The factor of safety was evaluated to assess the structural margin under the applied loads.

A simplified definition is:

$$
FOS=\frac{\sigma_{yield}}{\sigma_{VM,max}}
$$

where:

* \(\sigma_{yield}\) = material yield strength
* \(\sigma_{VM,max}\) = maximum Von Mises stress

A factor of safety greater than the required design threshold indicates that the component satisfies the specified strength requirement under the modeled loading condition.

---

## Topology Optimization

Topology optimization was used to identify the most efficient material distribution within the design space.

The fundamental concept is:

```text
Initial Design
      ↓
FEA Load Path Analysis
      ↓
Identify Material Utilization
      ↓
Remove Low-Load Material
      ↓
Preserve Critical Load Paths
      ↓
Optimized Structure
```

The optimization process attempts to retain material where it contributes significantly to structural performance while removing material from regions with relatively low structural contribution.

---

## Topology Optimization Formulation

A simplified topology optimization problem can be expressed as:

$$
\min_{\rho} M(\rho)
$$

subject to:

$$
C(\rho)\leq C_{max}
$$

and:

$$
V(\rho)\leq V_{target}
$$

where:

* \(\rho\) = material density/design variable
* \(M\) = structural mass
* \(C\) = compliance
* \(V\) = material volume

The optimization attempts to minimize material usage while satisfying structural performance requirements.

---

## Design Space

The original bracket geometry can be separated into:

### Design Region

Material that can potentially be removed or reshaped.

### Non-Design Region

Critical interfaces that must remain intact, such as:

* Bolt holes
* Motor mounting surfaces
* Frame attachment locations
* Required connection interfaces

Conceptually:

```text
┌─────────────────────────────┐
│ Non-Design │ Design Region  │
│   Region   │               │
│            │  Material     │
│  Mounting  │  available    │
│ Interface  │  for removal  │
└─────────────────────────────┘
```

This prevents the optimization process from removing material from critical mounting interfaces.

---

## Optimization Constraints

The topology optimization was subject to structural constraints such as:

* Maximum allowable deformation
* Required stiffness
* Maximum allowable stress
* Minimum factor of safety
* Preserved mounting interfaces
* Target material volume/mass

The optimization therefore sought to reduce weight while maintaining structural requirements.

---

## Optimized Geometry

The topology optimization generated a more efficient material distribution.

The typical transformation is:

```text
Original Geometry

████████████████████
████████████████████
████████████████████
████████████████████


        ↓
  Topology Optimization
        ↓


Optimized Geometry

████████████████████
██████        ██████
████          ██████
███             ███
```

The resulting geometry concentrates material along major load paths while reducing material in regions with lower structural contribution.

The topology result can subsequently be converted into a manufacturable CAD geometry.

---

## Design Reconstruction

The raw topology optimization result may not be directly suitable for manufacturing.

Therefore, the optimized topology can be reconstructed into a cleaner CAD design while preserving the important structural load paths.

The reconstruction process involves:

```text
Topology Result
      ↓
Interpret Load Paths
      ↓
Smooth Geometry
      ↓
Add Manufacturing Features
      ↓
Rebuild CAD Model
      ↓
Validation FEA
```

This step is important because a mathematically optimized geometry may contain irregular or complex features that are difficult to manufacture.

---

## Validation FEA

After generating the optimized geometry, a second structural FEA was performed.

The optimized design was evaluated under the same or equivalent loading and boundary conditions used for the baseline design.

The validation process checks:

* Maximum stress
* Total deformation
* Factor of safety
* Structural stiffness
* Weight reduction

This ensures that weight reduction does not compromise structural performance.

---

## Results

The optimized motor mounting bracket demonstrated a potential:

### **20–30% Weight Reduction**

while maintaining the required:

* Structural strength
* Stiffness
* Factor of safety
* Critical mounting interfaces

A comparison framework is:

| Parameter             | Original Design |              Optimized Design |
| --------------------- | --------------: | ----------------------------: |
| Mass                  |        Baseline |                       Reduced |
| Weight Reduction      |               — |          **20–30% potential** |
| Structural Strength   |        Required |                    Maintained |
| Stiffness             |        Baseline | Maintained within constraints |
| Factor of Safety      |        Required |                    Maintained |
| Material Distribution |    Conventional |            Topology Optimized |

---

## Key Findings

### 1. Material can be removed from low-load regions

FEA results identified regions with relatively low structural contribution that could be targeted for material reduction.

### 2. Load paths must be preserved

Material around mounting interfaces and major load-transfer paths is structurally important and must remain intact.

### 3. Weight reduction requires structural validation

Removing material without performing validation FEA can result in excessive stress or deformation.

The optimization therefore follows:

```text
Weight Reduction
       +
Structural Validation
       ↓
Acceptable Lightweight Design
```

### 4. Topology optimization improves material efficiency

The optimized geometry places material where it contributes more effectively to carrying operational loads.

### 5. Lightweighting has potential EV benefits

Reducing component mass can contribute to lower overall vehicle mass and potentially improve:

* Energy efficiency
* Vehicle range
* Dynamic performance
* Material utilization

---

## Engineering Trade-Off

The design problem can be viewed as a balance between:

$$
Weight \leftrightarrow Strength \leftrightarrow Stiffness
$$

Increasing weight generally provides additional structural material, while aggressive weight reduction can increase:

* Stress concentration
* Deformation
* Manufacturing complexity

The selected design therefore represents a compromise between lightweighting and structural performance.

---

## Recommended Visualizations

The GitHub repository can include the following images from the CAD/FEA analysis:

### 1. Initial CAD Model

Show the original motor mount geometry.

### 2. Mesh Model

Show the finite-element mesh used for structural analysis.

### 3. Boundary Conditions

Display fixed mounting locations and applied loads.

### 4. Von Mises Stress Contour

Show the stress distribution across the bracket.

### 5. Total Deformation Contour

Show the deformation response under operating loads.

### 6. Topology Optimization Result

Show the material distribution generated by the optimization.

### 7. Final Optimized CAD Model

Show the reconstructed manufacturable geometry.

### 8. Before vs After Comparison

A useful final figure is:

```text
Original Design        Optimized Design

████████████           ███████████
████████████           ███     ███
████████████     →     ██       ██
████████████           ███     ███
```

This makes the weight-reduction result immediately visible to a recruiter.

---

## Project Structure

A recommended repository structure is:

```text
Topology-Optimization-EV-Motor-Mount/
│
├── CAD/
│   ├── initial_design/
│   └── optimized_design/
│
├── FEA/
│   ├── baseline/
│   └── optimized/
│
├── results/
│   ├── stress/
│   ├── deformation/
│   ├── factor_of_safety/
│   └── weight_comparison/
│
├── images/
│   ├── cad_model.png
│   ├── mesh.png
│   ├── stress_result.png
│   ├── deformation_result.png
│   ├── topology_result.png
│   └── optimized_design.png
│
├── documentation/
│   └── project_report.pdf
│
└── README.md
```

---

## Software and Tools

| Tool                  | Purpose                                   |
| --------------------- | ----------------------------------------- |
| CAD Software          | Motor mount modeling                      |
| FEA Software          | Static structural analysis                |
| Topology Optimization | Material distribution optimization        |
| Python                | Optional post-processing/data analysis    |
| Excel/CSV             | Result comparison and calculations        |
| Git/GitHub            | Project documentation and version control |

The specific CAD/FEA software used can be added to this section, for example **ANSYS, SolidWorks, Fusion 360, Abaqus, or Altair Inspire**, depending on the actual implementation.

---

## Reproducibility

The project can be reproduced through the following workflow:

1. Define motor mounting requirements.
2. Develop the initial bracket geometry in CAD.
3. Assign material properties.
4. Import the geometry into the FEA environment.
5. Generate an appropriate finite-element mesh.
6. Apply mounting constraints.
7. Apply representative operating loads.
8. Perform static structural FEA.
9. Evaluate Von Mises stress and deformation.
10. Calculate the factor of safety.
11. Identify low-load regions.
12. Define design and non-design regions.
13. Set topology optimization objectives and constraints.
14. Run the topology optimization.
15. Reconstruct the optimized geometry in CAD.
16. Perform validation FEA.
17. Compare the original and optimized designs.
18. Calculate the resulting weight reduction.

---

## Testing and Validation

The optimized design should be tested against the critical operating load cases.

Example validation matrix:

| Load Case         |    Stress | Deformation |       FOS | Status    |
| ----------------- | --------: | ----------: | --------: | --------- |
| Vertical Load     | Evaluated |   Evaluated | Evaluated | Validated |
| Motor Torque      | Evaluated |   Evaluated | Evaluated | Validated |
| Acceleration Load | Evaluated |   Evaluated | Evaluated | Validated |
| Combined Load     | Evaluated |   Evaluated | Evaluated | Validated |

The final design should satisfy the specified structural requirements for all relevant load cases.

---

## Limitations

The analysis is dependent on the assumptions made regarding:

* Loading conditions
* Boundary conditions
* Material properties
* Manufacturing method
* Mesh quality
* Contact assumptions
* Environmental conditions

A more comprehensive engineering validation would also consider:

* Fatigue loading
* Dynamic loads
* Modal analysis
* Vibration
* Thermal effects
* Bolt preload
* Contact behavior
* Manufacturing tolerances

---

## Future Improvements

### 1. Fatigue Analysis

Evaluate fatigue life under repeated motor loading and vibration cycles.

### 2. Modal Analysis

Determine the natural frequencies and mode shapes of the optimized motor mount.

This is particularly important for EV applications because motor vibration can interact with structural resonances.

### 3. Multi-Load-Case Optimization

Perform topology optimization considering multiple simultaneous loading conditions instead of a single dominant load case.

### 4. Manufacturing Constraints

Incorporate manufacturing constraints such as:

* Minimum feature size
* Casting constraints
* Machining accessibility
* Additive manufacturing constraints
* Draft angles

### 5. Material Comparison

Compare alternative lightweight materials such as:

* Aluminum alloys
* High-strength steels
* Magnesium alloys
* Fiber-reinforced composites

### 6. Design for Manufacturing

Further refine the optimized geometry to reduce manufacturing complexity and production cost.

### 7. Experimental Validation

Manufacture a prototype and validate the FEA predictions through physical testing.

---

## Key Concepts Demonstrated

This project demonstrates practical knowledge of:

* Mechanical Design
* CAD Modeling
* Finite Element Analysis
* Static Structural Analysis
* Topology Optimization
* Lightweight Design
* Stress Analysis
* Deformation Analysis
* Von Mises Stress
* Factor of Safety
* Structural Stiffness
* Load Path Analysis
* Design Optimization
* EV Powertrain Components
* Engineering Simulation
* Design Validation
* Weight Reduction
* Design for Manufacturing

---

## Conclusion

The **Topology Optimization of Lightweight EV Motor Mount** project demonstrates a systematic approach to lightweight structural design by combining **CAD modeling, static FEA, and topology optimization**.

The initial motor mounting bracket was analyzed to identify critical stress and deformation regions. Topology optimization was then applied to remove material from low-load regions while preserving critical load paths and mounting interfaces.

The optimized design demonstrated the potential for approximately **20–30% weight reduction** while maintaining the required structural strength, stiffness, and safety constraints.

The project highlights how simulation-driven engineering can be used to develop **lighter and structurally efficient EV components** while maintaining the performance requirements necessary for practical applications.
