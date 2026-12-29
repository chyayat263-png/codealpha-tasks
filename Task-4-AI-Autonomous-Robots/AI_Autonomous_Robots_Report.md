# Role of AI in Autonomous Robots
**Task 4: Mini Project | CodeAlpha Robotics & Automation**  
**Name:** Muhammad Jalal  
**Intern ID:** CA/DF1/499236

## Abstract
An autonomous robot performs tasks in a changing environment with limited human control. Artificial intelligence (AI) helps it interpret sensor data, estimate where it is, decide what to do and improve from data. This report explains these roles, reviews applications and challenges, and proposes a small mobile robot that combines conventional control with AI-based object recognition.

## 1. Introduction
Traditional industrial robots repeat programmed motions in carefully arranged cells. This works well when parts, positions and lighting stay the same. It works poorly in homes, farms, hospitals and roads, where obstacles move and objects vary. Writing a separate rule for every possible situation is not practical.

AI addresses part of this problem. Instead of relying only on fixed instructions, a robot can use models that recognise patterns, handle uncertainty and choose between actions. Autonomy is a matter of degree: a floor-cleaning robot, a warehouse vehicle and a self-driving car differ greatly in how much they must understand and how serious their mistakes can be.

The objectives of this project are to describe where AI is used in an autonomous robot, to compare common techniques, to identify limitations and to propose a simple design that a student team could build.

## 2. Architecture of an Autonomous Robot
An autonomous robot is usually described as a loop of sensing, understanding, planning and acting. The results of each action change what the sensors read next, so the loop runs continuously.

| Layer | Purpose | Typical parts or methods |
|---|---|---|
| Sensing | Collect data | Camera, LiDAR, ultrasonic, IMU, wheel encoders |
| Perception | Understand surroundings | Object detection, segmentation |
| State estimation | Find position and map | Kalman filter, particle filter, SLAM |
| Planning | Choose path and actions | A*, sampling-based planners, behaviour trees |
| Control | Execute the plan | PID, model predictive control |

Not every layer needs machine learning. A PID speed controller is simple and predictable, while recognising a person in a camera image is much easier with a trained neural network. Good designs use AI where it adds value and keep well-understood methods elsewhere.

## 3. Key Roles of AI
### 3.1 Perception
Deep neural networks learn visual features from large sets of examples [1]. In a robot, they can detect people, shelves, crops or road signs, and segmentation models can mark which parts of an image are safe to drive on. Performance depends strongly on how similar the training data is to the real environment. A detector trained in bright daylight may fail at night or in rain.

### 3.2 Localization and mapping
A robot must know where it is. Wheel odometry drifts as wheels slip, and satellite positioning is often unavailable indoors. Probabilistic methods combine several noisy sources and keep track of uncertainty [2]. Simultaneous localization and mapping (SLAM) builds a map while locating the robot within it. Learned models can help by recognising previously visited places.

### 3.3 Planning and decision making
Given a map and a goal, search algorithms such as A* find a route, and a local planner adjusts it to avoid new obstacles [3]. Higher-level decisions, such as whether to recharge or finish a delivery first, can be handled by state machines, behaviour trees or methods that weigh the expected value of each choice [4].

### 3.4 Learning to act
In reinforcement learning, an agent improves its behaviour by receiving rewards. In imitation learning, it copies demonstrations. Neural networks have been trained to map camera images directly to robot motor commands for manipulation tasks [5]. Training is often done partly in simulation because real trials are slow and can damage equipment. The difference between simulation and reality must then be managed, for instance by varying lighting, friction and object appearance during training.

### 3.5 Human-robot interaction
Speech recognition and language models allow people to give instructions in everyday words. Vision-language-action models aim to connect an instruction and a camera view to robot actions [6]. This is an active research area. A fluent response does not guarantee a correct or safe action, so independent checks are still required.

## 4. Comparison of Approaches
| Approach | Strengths | Weaknesses | Suitable use |
|---|---|---|---|
| Rule-based | Predictable, easy to test | Breaks in unplanned cases | Safety stops, fixed sequences |
| Supervised learning | Strong recognition | Needs labelled data | Object detection |
| Reinforcement learning | Can discover complex behaviour | Many trials; reward design is hard | Locomotion, manipulation |
| Imitation learning | Learns from human examples | Limited by demonstrations | Picking and placing |
| Hybrid | Balances flexibility and safety | Harder to integrate | Most practical robots |

## 5. Applications
**Manufacturing and logistics.** Autonomous mobile robots move goods between stations and route around people and pallets. Vision systems help arms pick mixed parts and inspect products for defects.

**Healthcare.** Delivery robots carry supplies in hospitals, and rehabilitation devices can adapt assistance to a patient. Most surgical robots in clinical use are controlled by a surgeon, so they should not be described as fully autonomous.

**Agriculture.** Robots can distinguish crops from weeds and apply treatment only where needed, which can reduce chemical use. Dust, mud and changing plant growth make perception difficult.

**Transport and exploration.** Self-driving vehicles and drones combine several sensors to navigate. Planetary rovers need onboard autonomy because communication delays prevent direct real-time driving.

**Domestic and service robots.** Cleaning robots map rooms, avoid stairs and return to their chargers. They show that limited, well-defined autonomy can be very useful.

## 6. Challenges and Ethics
**Reliability.** A model may be confidently wrong when it sees something unlike its training data. Testing cannot cover every situation, so robots need a safe fallback such as slowing, stopping or asking for help.

**Computing and power.** Large models need processing power and energy, which are limited on a small robot. Sending data to a remote server adds delay and depends on the network. Time-critical functions should run on board.

**Privacy and security.** Cameras and microphones can record people without their awareness. Data collection should be limited, stored securely and explained to users. Connected robots must also be protected against unauthorised control.

**Accountability and work.** When an autonomous system causes harm, responsibility may involve the manufacturer, software developer and operator, so decisions should be logged. Automation can remove some tasks while creating others in maintenance and supervision, which makes retraining important.

## 7. Proposed Mini Project: Smart Delivery Robot
The proposal is a small indoor robot that carries a light item between marked points and stops for people and obstacles. It is a design concept and has not yet been built or tested.

| Part | Choice | Role |
|---|---|---|
| Computer | Raspberry Pi | Vision and decisions |
| Microcontroller | Arduino | Motor and sensor control |
| Vision | Camera with a lightweight detector | Recognise people and markers |
| Distance | Ultrasonic sensors | Short-range obstacle stop |
| Motion | Two geared motors with encoders | Differential drive |
| Software | Python, OpenCV | Image processing |

**Operation.** The user selects a destination. The robot follows a route between visual markers. The camera detector identifies people, and the robot slows near them. The microcontroller stops the motors whenever the measured distance falls below a set limit, even if the vision program has failed. This separation keeps the basic safety action simple.

**Development plan.** Week 1: assemble the chassis and test motors. Week 2: add distance sensing and the stop function. Week 3: add marker and person detection. Week 4: integrate, test and document.

**Evaluation.** The team would record the delivery success rate over repeated runs, stopping distance, false and missed detections and battery life, under both bright and dim lighting.

## 8. Future Scope and Conclusion
Likely areas of progress include more efficient models that run on board, better transfer from simulation to reality, cooperation between multiple robots and language-based instruction. Each requires evidence that the system behaves safely, not only impressive demonstrations.

AI allows robots to move beyond fixed, repetitive motion by helping them perceive, estimate, plan and learn. It does not replace mechanical design, control engineering or safety practice. The most practical approach today is a hybrid one, in which learned models handle variable inputs and simple, testable rules limit what the robot may do.

## References
[1] Y. LeCun, Y. Bengio and G. Hinton, “Deep learning,” *Nature*, vol. 521, pp. 436–444, 2015.  
[2] S. Thrun, W. Burgard and D. Fox, *Probabilistic Robotics*. MIT Press, 2005.  
[3] R. Siegwart, I. Nourbakhsh and D. Scaramuzza, *Introduction to Autonomous Mobile Robots*, 2nd ed. MIT Press, 2011.  
[4] S. Russell and P. Norvig, *Artificial Intelligence: A Modern Approach*, 4th ed. Pearson, 2020.  
[5] S. Levine, C. Finn, T. Darrell and P. Abbeel, “End-to-end training of deep visuomotor policies,” *Journal of Machine Learning Research*, vol. 17, no. 39, 2016.  
[6] A. Brohan et al., “RT-2: Vision-language-action models transfer web knowledge to robotic control,” arXiv:2307.15818, 2023.
