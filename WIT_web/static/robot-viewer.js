(function () {
  'use strict';

  const canvas = document.getElementById('robotCanvas');
  const status = document.getElementById('modelStatus');
  if (!canvas || !window.THREE || !window.URDFLoader) {
    if (status) {
      status.textContent = '三维组件加载失败';
      status.className = 'model-status error';
    }
    return;
  }

  const scene = new THREE.Scene();
  const renderer = new THREE.WebGLRenderer({ canvas, antialias: true, alpha: true });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
  renderer.outputEncoding = THREE.sRGBEncoding;
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFSoftShadowMap;

  const camera = new THREE.PerspectiveCamera(38, 1, 0.01, 20);
  camera.up.set(0, 0, 1);
  const target = new THREE.Vector3(0, 0, 0.24);
  let yaw = -0.78;
  let pitch = 0.46;
  let radius = 1.05;

  function updateCamera() {
    const horizontal = radius * Math.cos(pitch);
    camera.position.set(
      target.x + horizontal * Math.cos(yaw),
      target.y + horizontal * Math.sin(yaw),
      target.z + radius * Math.sin(pitch),
    );
    camera.lookAt(target);
  }

  scene.add(new THREE.HemisphereLight(0xffffff, 0x506070, 1.45));
  const key = new THREE.DirectionalLight(0xffffff, 1.15);
  key.position.set(1.4, -1.1, 1.8);
  key.castShadow = true;
  scene.add(key);
  const fill = new THREE.DirectionalLight(0xbfd7ff, 0.5);
  fill.position.set(-1, 1, 0.8);
  scene.add(fill);

  const grid = new THREE.GridHelper(1.5, 20, 0x7893ba, 0xc4d2e8);
  grid.rotation.x = Math.PI / 2;
  grid.position.z = -0.002;
  scene.add(grid);

  let robot = null;
  let latestMotors = [];
  let previewFrame = null;
  let previewing = false;
  let manualSimulation = false;
  let trailLine = null;
  const trailPoints = [];

  function setJoint(name, value) {
    if (!robot || !Number.isFinite(value) || !robot.joints?.[name]) return;
    robot.setJointValue(name, value);
  }

  function applyMotorFeedback() {
    if (!robot || previewing || manualSimulation) return;
    latestMotors.forEach((motor) => {
      const position = Number(motor.position);
      if (!Number.isFinite(position)) return;
      if (motor.motor_id >= 1 && motor.motor_id <= 6) {
        setJoint(`joint${motor.motor_id}`, position);
      } else if (motor.motor_id === 7) {
        const opening = Math.min(0.05, Math.max(0, (-position / 5.7) * 0.05));
        setJoint('finger_left', opening);
        setJoint('finger_right', -opening);
      }
    });
  }

  function applyJointVector(joints) {
    if (!robot || !Array.isArray(joints)) return;
    joints.slice(0, 6).forEach((position, index) => setJoint(`joint${index + 1}`, Number(position)));
    if (Number.isFinite(Number(joints[6]))) {
      const opening = Math.min(0.05, Math.max(0, (-Number(joints[6]) / 5.7) * 0.05));
      setJoint('finger_left', opening); setJoint('finger_right', -opening);
    }
    robot.updateMatrixWorld(true);
  }

  function endEffectorPosition() {
    const end = robot?.links?.gripper_base || robot?.links?.link6 || robot;
    return end ? end.getWorldPosition(new THREE.Vector3()) : null;
  }

  function redrawTrail() {
    if (trailLine) { scene.remove(trailLine); trailLine.geometry.dispose(); trailLine.material.dispose(); trailLine = null; }
    if (trailPoints.length < 2) return;
    const geometry = new THREE.BufferGeometry().setFromPoints(trailPoints);
    trailLine = new THREE.Line(geometry, new THREE.LineBasicMaterial({ color: 0x00bfa5, linewidth: 2 }));
    scene.add(trailLine);
  }

  function clearTrail() { trailPoints.length = 0; redrawTrail(); }

  function stopPreview() {
    previewing = false;
    if (previewFrame) cancelAnimationFrame(previewFrame);
    previewFrame = null;
    if (!manualSimulation) applyMotorFeedback();
  }

  function previewTrajectory(rows) {
    stopPreview(); clearTrail();
    if (!robot || !Array.isArray(rows) || rows.length < 2) return;
    previewing = true;
    const startTime = performance.now();
    const duration = rows[rows.length - 1].time;
    let trailCounter = 0;
    const tick = (now) => {
      if (!previewing) return;
      const elapsed = Math.min(duration, (now - startTime) / 1000);
      let right = rows.findIndex((row) => row.time >= elapsed);
      if (right < 1) right = 1;
      const a = rows[right - 1]; const b = rows[right];
      const alpha = Math.min(1, Math.max(0, (elapsed - a.time) / Math.max(1e-6, b.time - a.time)));
      const joints = a.joints.map((value, index) => value + (b.joints[index] - value) * alpha);
      applyJointVector(joints);
      if ((trailCounter += 1) % 3 === 0) { const point = endEffectorPosition(); if (point) { trailPoints.push(point.clone()); redrawTrail(); } }
      if (elapsed < duration) previewFrame = requestAnimationFrame(tick);
      else { previewing = false; previewFrame = null; if(!manualSimulation)setTimeout(applyMotorFeedback, 500); }
    };
    previewFrame = requestAnimationFrame(tick);
  }

  const loader = new URDFLoader();
  loader.load(
    '/description/urdf/ReBot_Arm_WIT.urdf',
    (loadedRobot) => {
      robot = loadedRobot;
      robot.traverse((child) => {
        if (child.isMesh) {
          child.castShadow = true;
          child.receiveShadow = true;
          if (child.material) {
            child.material.side = THREE.DoubleSide;
            child.material.needsUpdate = true;
          }
        }
      });
      scene.add(robot);
      applyMotorFeedback();
      status.textContent = '模型已加载';
      status.className = 'model-status loaded';
    },
    undefined,
    (error) => {
      console.error('URDF load failed', error);
      status.textContent = 'URDF/STL 模型加载失败，请检查静态资源';
      status.className = 'model-status error';
    },
  );

  function resize() {
    const width = Math.max(1, canvas.clientWidth);
    const height = Math.max(1, canvas.clientHeight);
    if (canvas.width !== Math.round(width * renderer.getPixelRatio()) ||
        canvas.height !== Math.round(height * renderer.getPixelRatio())) {
      renderer.setSize(width, height, false);
      camera.aspect = width / height;
      camera.updateProjectionMatrix();
    }
  }

  let dragging = false;
  let lastX = 0;
  let lastY = 0;
  canvas.addEventListener('pointerdown', (event) => {
    dragging = true;
    lastX = event.clientX;
    lastY = event.clientY;
    canvas.setPointerCapture(event.pointerId);
  });
  canvas.addEventListener('pointermove', (event) => {
    if (!dragging) return;
    yaw -= (event.clientX - lastX) * 0.008;
    pitch = Math.min(1.35, Math.max(-0.1, pitch + (event.clientY - lastY) * 0.006));
    lastX = event.clientX;
    lastY = event.clientY;
    updateCamera();
  });
  canvas.addEventListener('pointerup', () => { dragging = false; });
  canvas.addEventListener('pointercancel', () => { dragging = false; });
  canvas.addEventListener('wheel', (event) => {
    event.preventDefault();
    radius = Math.min(2.5, Math.max(0.38, radius * Math.exp(event.deltaY * 0.001)));
    updateCamera();
  }, { passive: false });

  function resetView() {
    yaw = -0.78;
    pitch = 0.46;
    radius = 1.05;
    updateCamera();
  }

  function animate() {
    resize();
    renderer.render(scene, camera);
    requestAnimationFrame(animate);
  }

  resetView();
  animate();
  window.robotViewer = {
    setMotors(motors) {
      latestMotors = Array.isArray(motors) ? motors : [];
      applyMotorFeedback();
    },
    setSimulatedJoints(joints) {
      manualSimulation = true;
      stopPreview();
      applyJointVector(joints);
    },
    useActualFeedback() {
      manualSimulation = false;
      stopPreview();
      applyMotorFeedback();
    },
    resetView,
    previewTrajectory,
    stopPreview,
    clearTrail,
  };
})();
