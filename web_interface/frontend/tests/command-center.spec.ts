import { expect, test, type Page } from '@playwright/test';
import { installMockFleet } from './mock-fleet';

function trackBrowserErrors(page: Page, ignoreHttpStatuses: number[] = []) {
  const errors: string[] = [];
  page.on('pageerror', err => {
    errors.push(`pageerror: ${String(err)}`);
  });
  page.on('console', msg => {
    if (msg.type() !== 'error') return;
    const text = msg.text();
    const ignored = ignoreHttpStatuses.some(
      code => text.includes('Failed to load resource') && text.includes(String(code))
    );
    if (!ignored) {
      errors.push(`console.error: ${text}`);
    }
  });
  return errors;
}

test.describe('DroneOS Command Center (mocked Fleet API)', () => {
  test('every screen loads with no console errors (including offline external plugin handling)', async ({ page }) => {
    const errors = trackBrowserErrors(page, [503]);
    const mock = await installMockFleet(page, { includeOfflineExternalPlugin: true });

    try {
      // 1. Fleet (/fleet)
      await page.goto('/fleet');
      await expect(page.locator('.v1-topbar')).toBeVisible();
      await expect(page.getByRole('region', { name: 'Fleet List' })).toBeVisible();
      expect(mock.requests.some(r => r.method === 'GET' && r.path === '/me')).toBe(true);

      // 2. Plan (/plan) + offline external plugin graceful fallback
      await page.locator('.v1-nav button', { hasText: 'Plan' }).click();
      await expect(page.locator('.v1-map-summary-pill')).toContainText('60 × 40 m');
      await page.locator('.ui-tile', { hasText: 'Dispatch' }).click();
      await expect(page.getByText('Dispatch service offline')).toBeVisible();
      await page.locator('.ui-tile', { hasText: 'Inspect' }).click();

      // 3. Preflight (/plan/preflight)
      await page.getByRole('button', { name: /Continue to preflight/i }).click();
      await expect(page.getByTestId('bvlos-preflight')).toBeVisible();

      // 4. Fly (/fly/drone1)
      await page.locator('.v1-nav button', { hasText: 'Fly' }).click();
      await expect(page.locator('.v1-fly-screen')).toBeVisible();
      await expect(page.getByRole('region', { name: 'Telemetry Safety Bar' })).toBeVisible();

      // 5. Review (/review)
      await page.locator('.v1-nav button', { hasText: 'Review' }).click();
      await expect(page.getByRole('region', { name: 'Flights and Jobs' })).toBeVisible();

      // 6. Settings (/settings) + admin sub-sections
      await page.getByRole('button', { name: 'Settings' }).click();
      const settingsNav = page.getByRole('navigation', { name: 'Settings Sections' });
      await expect(settingsNav).toBeVisible();
      await settingsNav.getByRole('button', { name: 'Drones' }).click();
      await expect(page.getByRole('region', { name: 'Drones and BVLOS' })).toBeVisible();
      await settingsNav.getByRole('button', { name: 'People and roles' }).click();
      await expect(page.getByRole('region', { name: 'People and Roles' })).toBeVisible();
      await settingsNav.getByRole('button', { name: 'Plugins' }).click();
      await expect(page.getByRole('region', { name: 'Plugins' })).toBeVisible();
      await settingsNav.getByRole('button', { name: 'Diagnostics' }).click();
      await expect(page.locator('.mn-raw')).toContainText('arming_state');

      expect(errors).toEqual([]);
    } finally {
      mock.dispose();
    }
  });

  test('Fleet: 3 drones listed; selecting one on rail or map updates inspector without taking control', async ({ page }) => {
    const errors = trackBrowserErrors(page);
    const mock = await installMockFleet(page);

    try {
      await page.goto('/fleet');
      const fleetRail = page.getByRole('region', { name: 'Fleet List' });
      const inspector = page.getByRole('region', { name: 'Selected Drone Details' });

      await expect(fleetRail.locator('.ui-card')).toHaveCount(3);
      const listed = await fleetRail.locator('.ui-card .ui-card-title').allTextContents();
      expect(listed).toEqual(['drone1', 'drone2', 'drone3']);

      // Select drone2 in rail -> inspector shows drone2 battery (82%) & satellites (12 sats)
      await fleetRail.locator('.ui-card', { hasText: 'drone2' }).click();
      await expect(inspector.locator('.v1-inspector-name')).toHaveText('drone2');
      await expect(inspector).toContainText('82%');
      await expect(inspector).toContainText('12 sats');
      await expect(inspector).toContainText('No pilot in control');
      await expect(page.locator('.fm-drone-node.is-selected strong')).toHaveText('drone2');

      // Select drone3 via its Leaflet map marker while live telemetry pushes -> updates inspector
      mock.pushTelemetry();
      await page.locator('.fm-nonoverlap-label', { hasText: 'drone3' }).click();
      await expect(inspector.locator('.v1-inspector-name')).toHaveText('drone3');
      await expect(inspector).toContainText('88%');
      await expect(inspector).toContainText('15 sats');

      // Selecting drones never sends a /control or command request
      expect(mock.commands).toEqual([]);
      expect(errors).toEqual([]);
    } finally {
      mock.dispose();
    }
  });

  test('Fly: take control, takeoff, hold, return home, land send exact requests; UI reflects pushed state', async ({ page }) => {
    const errors = trackBrowserErrors(page);
    const mock = await installMockFleet(page);

    try {
      await page.goto('/fly/drone1');
      const actionBar = page.getByRole('region', { name: 'Flight Action Bar' });
      const telemetryBar = page.getByRole('region', { name: 'Telemetry Safety Bar' });
      await expect(actionBar).toBeVisible();

      // Verify emergency-stop hint does not overlap button
      const hintGap = await page.evaluate(() => {
        const hint = document.querySelector('.v1-kill-hint');
        const btn = document.querySelector('[data-testid="emergency-stop"]');
        if (!hint || !btn) return -1;
        return btn.getBoundingClientRect().left - hint.getBoundingClientRect().right;
      });
      expect(hintGap).toBeGreaterThanOrEqual(4);

      // 1. Take control -> POST /drones/drone1/control { force: false }
      await actionBar.getByRole('button', { name: 'Take control' }).click();
      await expect.poll(() => mock.commands.length).toBe(1);
      expect(mock.commands[0]).toMatchObject({
        method: 'POST',
        path: '/drones/drone1/control',
        drone: 'drone1',
        command: 'control',
        args: { force: false },
      });
      await expect(actionBar).toContainText('In control');
      await expect(actionBar).toContainText('admin (you)');

      // 2. Open Manual drawer, set 18 m AGL, click Take off -> POST /drones/drone1/takeoff { altitude: 18 }
      await page.getByRole('region', { name: 'Mission Progress' }).getByRole('button', { name: /Manual/i }).click();
      const altInput = page.getByLabel('Manual altitude (m AGL)');
      await altInput.fill('18');
      await page.locator('.v1-manual-drawer').getByRole('button', { name: 'Take off' }).click();

      await expect.poll(() => mock.commands.length).toBe(2);
      expect(mock.commands[1]).toMatchObject({
        method: 'POST',
        path: '/drones/drone1/takeoff',
        drone: 'drone1',
        command: 'takeoff',
        args: { altitude: 18 },
      });

      // Push airborne state over WebSocket -> UI reflects 18 m AGL & 4.5 m/s speed & enabled flight buttons
      mock.updateDrone('drone1', {
        armed: true,
        mode: 'AUTO_TAKEOFF',
        landed_state: 'AIRBORNE',
        position: { north: 12, east: 5, altitude: 18 },
        velocity: { north: 4.5, east: 0, down: 0 },
      });
      await expect(page.getByTestId('safety-speed')).toContainText('4.5');
      await expect(telemetryBar).toContainText('18m AGL');
      await expect(page.getByRole('region', { name: 'Fleet Rail' })).toContainText('FLYING');

      // 3. Hold -> POST /drones/drone1/hold {}
      await actionBar.getByRole('button', { name: 'Hold' }).click();
      await expect.poll(() => mock.commands.length).toBe(3);
      expect(mock.commands[2]).toMatchObject({
        method: 'POST',
        path: '/drones/drone1/hold',
        drone: 'drone1',
        command: 'hold',
        args: {},
      });
      mock.updateDrone('drone1', {
        mode: 'AUTO_LOITER',
        velocity: { north: 0, east: 0, down: 0 },
      });
      await expect(page.getByTestId('safety-speed')).toContainText('0.0');
      await expect(page.getByRole('region', { name: 'Mission Progress' })).toContainText('Flying · LOITER');

      // 4. Return home -> POST /drones/drone1/return_home {}
      await actionBar.getByRole('button', { name: 'Return home' }).click();
      await expect.poll(() => mock.commands.length).toBe(4);
      expect(mock.commands[3]).toMatchObject({
        method: 'POST',
        path: '/drones/drone1/return_home',
        drone: 'drone1',
        command: 'return_home',
        args: {},
      });
      mock.updateDrone('drone1', { mode: 'AUTO_RTL' });
      await expect(page.getByRole('region', { name: 'Fleet Rail' })).toContainText('RTL');

      // 5. Land -> POST /drones/drone1/land {}
      await actionBar.getByRole('button', { name: 'Land' }).click();
      await expect.poll(() => mock.commands.length).toBe(5);
      expect(mock.commands[4]).toMatchObject({
        method: 'POST',
        path: '/drones/drone1/land',
        drone: 'drone1',
        command: 'land',
        args: {},
      });
      mock.updateDrone('drone1', {
        armed: false,
        mode: 'AUTO_LAND',
        landed_state: 'ON_GROUND',
        position: { north: 0, east: 0, altitude: 0 },
      });
      await expect(page.getByRole('region', { name: 'Mission Progress' })).toContainText('Idle on ground');
      await expect(page.getByRole('region', { name: 'Fleet Rail' }).locator('.ui-card', { hasText: 'drone1' })).toContainText('READY');
      expect(errors).toEqual([]);
    } finally {
      mock.dispose();
    }
  });

  test('Emergency stop: short click sends nothing; 2-second hold sends kill and reflects terminated state', async ({ page }) => {
    const errors = trackBrowserErrors(page);
    const mock = await installMockFleet(page);

    try {
      mock.updateDrone('drone2', {
        armed: true,
        mode: 'AUTO_LOITER',
        landed_state: 'AIRBORNE',
        controller: 'admin',
        position: { north: 5, east: 5, altitude: 15 },
      });

      await page.goto('/fly/drone2');
      const killBtn = page.getByTestId('emergency-stop');
      await expect(killBtn).toBeVisible();

      const box = await killBtn.boundingBox();
      expect(box).not.toBeNull();

      // 1. Short click (~150 ms) -> shows hold nudge, sends NO request
      await page.mouse.move(box!.x + box!.width / 2, box!.y + box!.height / 2);
      await page.mouse.down();
      await page.waitForTimeout(150);
      await page.mouse.up();

      await expect(killBtn).toContainText('HOLD 2S TO STOP');
      await page.waitForTimeout(300);
      expect(mock.commands.filter(c => c.command === 'kill')).toHaveLength(0);

      // 2. Continuous 2-second hold (~2200 ms) -> sends POST /drones/drone2/kill
      const box2 = await killBtn.boundingBox();
      await page.mouse.move(box2!.x + box2!.width / 2, box2!.y + box2!.height / 2);
      await page.mouse.down();
      await expect.poll(() => mock.commands.filter(c => c.command === 'kill').length, { timeout: 4000 }).toBe(1);
      await page.mouse.up();

      expect(mock.commands.find(c => c.command === 'kill')).toMatchObject({
        method: 'POST',
        path: '/drones/drone2/kill',
        drone: 'drone2',
        command: 'kill',
      });

      // Push PX4 terminated state -> Fleet Rail shows CRIT · TERMINATED
      mock.updateDrone('drone2', {
        armed: false,
        mode: 'TERMINATION',
        position: { altitude: 0.2 },
      });
      await expect(
        page.getByRole('region', { name: 'Fleet Rail' }).locator('.ui-card', { hasText: 'drone2' })
      ).toContainText('CRIT · TERMINATED');
      expect(errors).toEqual([]);
    } finally {
      mock.dispose();
    }
  });

  test('Emergency stop: disabled for disarmed online drone with reason; 2.2-second hold sends no kill', async ({ page }) => {
    const errors = trackBrowserErrors(page);
    const mock = await installMockFleet(page);

    try {
      await page.goto('/fly/drone1');
      const killBtn = page.getByTestId('emergency-stop');
      const killHint = page.locator('.v1-kill-hint');
      await expect(killBtn).toBeVisible();

      const box = await killBtn.boundingBox();
      expect(box).not.toBeNull();

      // Continuous 2.2 s hold on a disarmed online drone must send no kill request
      await page.mouse.move(box!.x + box!.width / 2, box!.y + box!.height / 2);
      await page.mouse.down();
      await page.waitForTimeout(2200);
      await page.mouse.up();

      expect(mock.commands.filter(c => c.command === 'kill')).toHaveLength(0);
      await expect(killBtn).toBeDisabled();
      await expect(killHint).toHaveText('drone1 is disarmed: motors are already stopped');
      await expect(killBtn).toHaveAttribute('title', 'drone1 is disarmed: motors are already stopped');

      // Mid-hold disarm cancels an in-progress hold before 2 s completes
      mock.updateDrone('drone1', { armed: true, mode: 'AUTO_LOITER', landed_state: 'AIRBORNE' });
      await expect(killBtn).toBeEnabled();
      const armedBox = await killBtn.boundingBox();
      expect(armedBox).not.toBeNull();
      await page.mouse.move(armedBox!.x + armedBox!.width / 2, armedBox!.y + armedBox!.height / 2);
      await page.mouse.down();
      await page.waitForTimeout(800);
      mock.updateDrone('drone1', { armed: false, landed_state: 'ON_GROUND' });
      await page.waitForTimeout(1500);
      await page.mouse.up();
      expect(mock.commands.filter(c => c.command === 'kill')).toHaveLength(0);
      await expect(killBtn).toBeDisabled();
      expect(errors).toEqual([]);
    } finally {
      mock.dispose();
    }
  });

  test('Emergency stop: disabled for offline drone and when no drone is selected, showing visible reasons', async ({ page }) => {
    const errors = trackBrowserErrors(page);
    const mock = await installMockFleet(page);
    const savedDrone1 = mock.drones.drone1;
    delete mock.drones.drone1;
    delete mock.drones.drone2;
    delete mock.drones.drone3;

    try {
      await page.goto('/fly');
      const killBtn = page.getByTestId('emergency-stop');
      const killHint = page.locator('.v1-kill-hint');

      // No drone selected
      await expect(killBtn).toBeDisabled();
      await expect(killHint).toHaveText('Select a drone first');
      await expect(killBtn).toHaveAttribute('title', 'Select a drone first');

      // Offline drone (even if last-known armed flag was true)
      mock.drones.drone1 = { ...savedDrone1, online: false, armed: true };
      mock.pushTelemetry();

      const offlineReason = "drone1 is offline: no telemetry, the fleet API won't send commands";
      await expect(killBtn).toBeDisabled();
      await expect(killHint).toHaveText(offlineReason);
      await expect(killBtn).toHaveAttribute('title', offlineReason);

      const box = await killBtn.boundingBox();
      expect(box).not.toBeNull();
      await page.mouse.move(box!.x + box!.width / 2, box!.y + box!.height / 2);
      await page.mouse.down();
      await page.waitForTimeout(2200);
      await page.mouse.up();

      expect(mock.commands.filter(c => c.command === 'kill')).toHaveLength(0);
      expect(errors).toEqual([]);
    } finally {
      mock.dispose();
    }
  });

  test('Emergency stop: enabled for armed airborne drone held by another pilot; shows pending hint and verbatim API result', async ({ page }) => {
    const errors = trackBrowserErrors(page);
    const mock = await installMockFleet(page);
    const apiMessage = 'Motors stopped: PX4 disarmed drone2 (ACCEPTED)';

    mock.updateDrone('drone2', {
      online: true,
      armed: true,
      mode: 'AUTO_LOITER',
      landed_state: 'AIRBORNE',
      controller: 'pilot1',
      position: { north: 5, east: 5, altitude: 20 },
    });
    mock.setCommandResponse('kill', {
      status: 200,
      delayMs: 1200,
      body: {
        drone: 'drone2',
        command: 'kill',
        ok: true,
        message: apiMessage,
      },
    });

    try {
      await page.goto('/fly/drone2');
      const actionBar = page.getByRole('region', { name: 'Flight Action Bar' });
      const killBtn = page.getByTestId('emergency-stop');
      const killHint = page.locator('.v1-kill-hint');

      await expect(actionBar).toContainText('Held by pilot1');
      await expect(actionBar.getByRole('button', { name: 'Hold' })).toBeDisabled();

      await expect(killBtn).toBeEnabled();
      await expect(killBtn).toHaveText('EMERGENCY STOP');
      await expect(killHint).toHaveText('Cuts all motors now. If flying, the drone falls. Hold 2 s');
      await expect(killBtn).toHaveAttribute(
        'title',
        'Emergency stop for drone2: PX4 force-disarm, motors stop at once; if flying it falls. Press and hold 2 s.'
      );

      const box = await killBtn.boundingBox();
      expect(box).not.toBeNull();
      await page.mouse.move(box!.x + box!.width / 2, box!.y + box!.height / 2);
      await page.mouse.down();
      await expect.poll(() => mock.commands.filter(c => c.command === 'kill').length, { timeout: 4000 }).toBe(1);
      await page.mouse.up();

      // Pending state while waiting for fleet API / PX4 confirmation
      await expect(killHint).toHaveText('Waiting for PX4…');
      await expect(killBtn).toBeEnabled();

      // Verbatim API message on settle; no hard-coded "motors killed"
      await expect(page.locator('.cc-note.ok')).toHaveText(`Emergency stop (drone2): ${apiMessage}`);
      await expect(page.locator('body')).not.toContainText('motors killed');
      expect(mock.commands.filter(c => c.command === 'kill')).toEqual([
        expect.objectContaining({
          method: 'POST',
          path: '/drones/drone2/kill',
          drone: 'drone2',
          command: 'kill',
        }),
      ]);
      expect(errors).toEqual([]);
    } finally {
      mock.dispose();
    }
  });

  test('Emergency stop: reports FAILED banner with API detail on 422 or unconfirmed response', async ({ page }) => {
    const errors = trackBrowserErrors(page, [422]);
    const mock = await installMockFleet(page);
    const detail422 =
      'kill: Emergency stop NOT confirmed: PX4 TEMPORARILY_REJECTED VEHICLE_CMD_COMPONENT_ARM_DISARM';

    mock.updateDrone('drone2', {
      online: true,
      armed: true,
      mode: 'AUTO_LOITER',
      landed_state: 'AIRBORNE',
      controller: 'pilot1',
      position: { north: 5, east: 5, altitude: 20 },
    });
    mock.setCommandResponse('kill', {
      status: 422,
      body: { detail: detail422 },
    });

    try {
      await page.goto('/fly/drone2');
      const killBtn = page.getByTestId('emergency-stop');
      await expect(killBtn).toBeEnabled();

      const hold2200 = async () => {
        const box = await killBtn.boundingBox();
        expect(box).not.toBeNull();
        const prevCount = mock.commands.filter(c => c.command === 'kill').length;
        await page.mouse.move(box!.x + box!.width / 2, box!.y + box!.height / 2);
        await page.mouse.down();
        await expect
          .poll(() => mock.commands.filter(c => c.command === 'kill').length, { timeout: 4000 })
          .toBe(prevCount + 1);
        await page.mouse.up();
      };

      // 1. 422 from fleet API -> FAILED banner with API detail, never success tone
      await hold2200();
      await expect(page.locator('.cc-note.bad')).toHaveText(`Emergency stop FAILED (drone2): ${detail422}`);
      await expect(page.locator('.cc-note.ok')).toHaveCount(0);
      await expect(page.locator('body')).not.toContainText('motors killed');

      // 2. 200 with ok !== true -> also FAILED banner, never success tone
      mock.setCommandResponse('kill', {
        status: 200,
        body: { drone: 'drone2', command: 'kill', ok: false, message: 'PX4 did not disarm' },
      });
      await hold2200();
      await expect(page.locator('.cc-note.bad')).toHaveText(
        'Emergency stop FAILED (drone2): PX4 did not disarm'
      );
      await expect(page.locator('.cc-note.ok')).toHaveCount(0);

      // 3. 200 with ok === true and empty message -> honest fallback without inventing motor state
      mock.setCommandResponse('kill', {
        status: 200,
        body: { drone: 'drone2', command: 'kill', ok: true, message: '' },
      });
      await hold2200();
      await expect(page.locator('.cc-note.ok')).toHaveText(
        'Emergency stop (drone2): fleet API reported success without detail'
      );
      await expect(page.locator('body')).not.toContainText('motors killed');
      expect(errors).toEqual([]);
    } finally {
      mock.dispose();
    }
  });

  test('Plan -> Preflight -> start mission sends job request and shows mock preflight check values', async ({ page }) => {
    const errors = trackBrowserErrors(page);
    const mock = await installMockFleet(page);
    // Give drone3 one non-blocking preflight warning to verify warning details + acceptance gate
    mock.preflights.drone3.failing = ['software'];
    mock.preflights.drone3.checks = mock.preflights.drone3.checks.map(c =>
      c.id === 'software' ? { ...c, ok: false, detail: 'Software release not frozen for BVLOS' } : c
    );

    try {
      await page.goto('/plan');
      await expect(page.locator('.v1-map-summary-pill')).toContainText('60 × 40 m');

      // Select drone3 and configure compact survey mission
      await page.getByLabel('Drone', { exact: true }).selectOption('drone3');
      await page.getByLabel('Rectangle length (m)').fill('30');
      await page.getByLabel('Rectangle width (m)').fill('20');
      await page.getByPlaceholder('Survey Block').fill('Mock Roof Survey');

      const continueBtn = page.getByRole('button', { name: /Continue to preflight/i });
      await expect(continueBtn).toBeEnabled();
      await continueBtn.click();

      // Preflight screen shows real check values from mock /drones/drone3/preflight
      await expect(page.getByTestId('bvlos-preflight')).toBeVisible();
      const batteryRow = page.locator('[data-check="battery"]');
      const gpsRow = page.locator('[data-check="gps"]');
      const swRow = page.locator('[data-check="software"]');

      await expect(batteryRow).toHaveAttribute('data-ok', '1');
      await expect(batteryRow).toContainText('Battery 88%');
      await expect(batteryRow).toContainText('88% (16.3 V, min 50%)');

      await expect(gpsRow).toHaveAttribute('data-ok', '1');
      await expect(gpsRow).toContainText('GPS: 3D fix, 15 satellites');

      // software is a non-BVLOS warning in mock data -> Authorize is locked until warning checkbox is accepted
      await expect(swRow).toHaveAttribute('data-ok', '0');
      await expect(swRow).toContainText('WARN');
      await expect(swRow).toContainText('Software release not frozen for BVLOS');

      const startBtn = page.locator('.v1-pf-footer').getByRole('button', { name: /Authorize & start/i });
      await expect(startBtn).toBeDisabled();

      await page.locator('.v1-pf-accept-box input[type="checkbox"]').check();
      await expect(startBtn).toBeEnabled();
      await startBtn.click();

      // Verify POST /drones/drone3/job payload and navigation to /fly/drone3 with running mission
      await expect(page).toHaveURL(/\/fly\/drone3$/);
      const jobCmd = mock.commands.find(c => c.command === 'job');
      expect(jobCmd).toBeDefined();
      expect(jobCmd).toMatchObject({
        method: 'POST',
        path: '/drones/drone3/job',
        drone: 'drone3',
      });
      expect(jobCmd!.args).toMatchObject({
        plugin: 'inspect',
        args: expect.objectContaining({
          title: 'Mock Roof Survey',
          altitude: 40,
        }),
      });
      await expect(page.getByRole('region', { name: 'Mission Progress' })).toContainText('Inspect · Mock Roof Survey');
      expect(errors).toEqual([]);
    } finally {
      mock.dispose();
    }
  });

  test('Preflight patrol fallback: falls back to onboard patrol command when patrol plugin returns 503', async ({ page }) => {
    const errors = trackBrowserErrors(page, [503]);
    const mock = await installMockFleet(page, { patrolJobServiceDown: true });
    // Clear remote_id warning so launch requires no extra checkbox
    mock.preflights.drone1.failing = [];
    mock.preflights.drone1.checks = mock.preflights.drone1.checks.map(c =>
      c.id === 'remote_id' ? { ...c, ok: true, detail: 'Attested module RID-01' } : c
    );

    try {
      await page.goto('/plan');
      await page.locator('.ui-tile', { hasText: 'Patrol' }).click();

      // Click two points on the map near center to build a 2-waypoint patrol route
      await page.mouse.click(940, 480);
      await page.mouse.click(1000, 480);

      await page.getByRole('button', { name: /Continue to preflight/i }).click();
      await expect(page.getByTestId('bvlos-preflight')).toBeVisible();

      const startBtn = page.locator('.v1-pf-footer').getByRole('button', { name: /Authorize & start/i });
      await expect(startBtn).toBeEnabled();
      await startBtn.click();

      await expect(page).toHaveURL(/\/fly\/drone1$/);
      expect(mock.commands.map(c => c.path)).toEqual([
        '/drones/drone1/job',
        '/drones/drone1/patrol',
      ]);
      expect(errors).toEqual([]);
    } finally {
      mock.dispose();
    }
  });

  test('Alerts: a pushed alert over the WebSocket shows the overlay; acknowledge clears it', async ({ page }) => {
    const errors = trackBrowserErrors(page);
    const mock = await installMockFleet(page);

    try {
      await page.goto('/fly/drone1');
      const overlayAlert = page.locator('.v1-fly-alert-overlay [data-testid="pilot-alert"]');
      await expect(overlayAlert).toHaveCount(0);

      // Push geofence breach alert over mocked WebSocket
      mock.pushAlert({ drone: 'drone1', kind: 'geofence' });

      await expect(overlayAlert).toBeVisible();
      await expect(page.getByTestId('pilot-alert-text')).toContainText('Geofence breached');
      await expect(page.getByTestId('pilot-alert-text')).toContainText('drone1');
      await expect(page.locator('.v1-topbar button[title="Open alerts"]')).toContainText('1 alert');

      // Acknowledge alert -> overlay clears and topbar unacknowledged chip disappears
      await page.locator('.v1-fly-alert-overlay').getByRole('button', { name: 'Acknowledge alert' }).click();
      await expect(overlayAlert).toHaveCount(0);
      await expect(page.locator('.v1-topbar button[title="Open alerts"]')).toHaveCount(0);
      expect(errors).toEqual([]);
    } finally {
      mock.dispose();
    }
  });

  test('Alerts: Fleet API / PX4 events are named for what happened, not shown as rejected commands', async ({ page }) => {
    const errors = trackBrowserErrors(page);
    const mock = await installMockFleet(page);

    try {
      await page.goto('/fly/drone1');
      mock.pushLog({ operator: 'px4', drone: 'drone1', command: 'gps_alert', args: { problems: ['jamming'] }, ok: false,
        message: 'GPS degraded: jamming' });
      mock.pushLog({ operator: 'fleet-api', drone: 'drone2', command: 'land', args: { landing_zone: 'not_checked' }, ok: false,
        message: 'landing zone NOT checked: no camera detections from this drone; landing anyway' });
      mock.pushLog({ operator: 'traffic', drone: 'drone3', command: 'traffic_alert', args: { icao: 'ABC123', tier: 'warning' }, ok: false,
        message: 'warning: aircraft ABC123 400 m away, +10 m relative altitude' });
      mock.pushLog({ operator: 'test-op', drone: 'drone1', command: 'goto', args: {}, ok: false, message: 'refused: outside fence' });

      await expect(page.getByTestId('pilot-alert-text')).toContainText('GPS degraded in flight', { timeout: 10000 });
      await page.locator('.v1-topbar button[title="Open alerts"]').click();
      const body = page.locator('body');
      await expect(body).toContainText('Landing without a landing-zone check');
      await expect(body).toContainText('Command rejected: goto');
      await expect(body).not.toContainText('Command rejected: gps alert');
      await expect(body).not.toContainText('Command rejected: land');
      await expect(body).not.toContainText('traffic alert');
      expect(errors).toEqual([]);
    } finally {
      mock.dispose();
    }
  });

  test('Review: flight from mock data renders track and timeline; FAA exports call export endpoints', async ({ page }) => {
    const errors = trackBrowserErrors(page);
    const mock = await installMockFleet(page);

    try {
      await page.goto('/review');
      const rail = page.getByRole('region', { name: 'Flights and Jobs' });
      await expect(rail.locator('.ui-card')).toHaveCount(1);
      await expect(rail).toContainText('drone1');
      await expect(rail).toContainText('North Yard Inspection');

      // Summary metrics + GPS track on Leaflet map + altitude timeline polyline
      const summary = page.getByRole('region', { name: 'Flight Summary and Timeline' });
      await expect(summary).toContainText('45.2 m');
      await expect(summary).toContainText('3 min 05 s');
      await expect.poll(() => page.locator('.fm-map .leaflet-overlay-pane svg path').count()).toBeGreaterThan(0);
      await expect(page.locator('.v1-lane-svg polyline')).toHaveAttribute('points', /.+/);

      // End-of-flight timeline pin (>80% through flight) anchors with right:% style (ReviewScreen fix)
      const landPinStyle = await page
        .locator('.v1-lane-pin', { hasText: 'land' })
        .first()
        .evaluate(el => (el as HTMLElement).style.right);
      expect(landPinStyle).not.toBe('');

      // Click FAA CSV -> calls GET /flights/flight-20261203-drone1/csv
      const [csvDownload] = await Promise.all([
        page.waitForEvent('download'),
        summary.getByRole('button', { name: 'FAA CSV' }).click(),
      ]);
      expect(csvDownload.suggestedFilename()).toBe('flight-20261203-drone1.csv');
      expect(
        mock.requests.some(r => r.method === 'GET' && r.path === '/flights/flight-20261203-drone1/csv')
      ).toBe(true);

      // Click FAA bundle (.zip) -> calls GET /flights/flight-20261203-drone1/bundle.zip
      const [zipDownload] = await Promise.all([
        page.waitForEvent('download'),
        page.getByTestId('faa-bundle').click(),
      ]);
      expect(zipDownload.suggestedFilename()).toBe('flight-20261203-drone1.bundle.zip');
      expect(
        mock.requests.some(r => r.method === 'GET' && r.path === '/flights/flight-20261203-drone1/bundle.zip')
      ).toBe(true);
      expect(errors).toEqual([]);
    } finally {
      mock.dispose();
    }
  });

  test('Review: selecting the second flight stays selected across 6-second list refresh polls', async ({ page }) => {
    const errors = trackBrowserErrors(page);
    const mock = await installMockFleet(page);

    const secondStartMs = Date.now() - 45 * 60 * 1000;
    mock.flights.push({
      ...mock.flights[0],
      id: 'flight-20261203-drone2',
      drone: 'drone2',
      operator: 'pilot1',
      start_iso: new Date(secondStartMs).toISOString(),
      end_iso: new Date(secondStartMs + 250 * 1000).toISOString(),
      duration_s: 250,
      airborne_s: 235,
      verdict: 'WARNING',
      headline: 'South Perimeter Patrol · 62 m peak AGL',
      altitude: {
        ...mock.flights[0].altitude,
        commanded_agl_m: 60,
        reported_max_agl_m: 62.4,
        effective_peak_agl_m: 62.4,
      },
    });

    try {
      await page.goto('/review');
      const rail = page.getByRole('region', { name: 'Flights and Jobs' });
      const summary = page.getByRole('region', { name: 'Flight Summary and Timeline' });

      await expect(rail.locator('.ui-card')).toHaveCount(2);
      const firstCard = rail.locator('.ui-card').nth(0);
      const secondCard = rail.locator('.ui-card').nth(1);

      await expect(firstCard).toHaveClass(/is-selected/);
      await expect(summary).toContainText('45.2 m');

      // Select the second flight and confirm its details are shown
      await secondCard.click();
      await expect(secondCard).toHaveClass(/is-selected/);
      await expect(firstCard).not.toHaveClass(/is-selected/);
      await expect(summary).toContainText('62.4 m');
      await expect(summary).toContainText('4 min 10 s');
      await expect(summary).toContainText('pilot1');

      const flightPollsBefore = mock.requests.filter(
        r => r.method === 'GET' && r.path === '/flights'
      ).length;

      // Wait ~7 s so at least one 6 s /flights poll completes
      await page.waitForTimeout(7000);

      const flightPollsAfter = mock.requests.filter(
        r => r.method === 'GET' && r.path === '/flights'
      ).length;
      expect(flightPollsAfter).toBeGreaterThan(flightPollsBefore);

      // Second flight stays selected and its details remain displayed
      await expect(secondCard).toHaveClass(/is-selected/);
      await expect(secondCard).toHaveAttribute('aria-pressed', 'true');
      await expect(firstCard).not.toHaveClass(/is-selected/);
      await expect(summary).toContainText('62.4 m');
      await expect(summary).toContainText('4 min 10 s');
      await expect(summary).toContainText('pilot1');
      expect(errors).toEqual([]);
    } finally {
      mock.dispose();
    }
  });

  test('Settings: geofence loads from mock data; editing and saving sends PUT /geofence', async ({ page }) => {
    const errors = trackBrowserErrors(page);
    const mock = await installMockFleet(page);

    try {
      await page.goto('/settings');
      const sitesPanel = page.getByRole('region', { name: 'Sites' });
      const rulesPanel = page.getByRole('region', { name: 'Site Rules' });

      // Existing mock geofence loads and renders corners, ceiling, and synced drone pills
      await expect(sitesPanel).toContainText('ACTIVE');
      await expect(sitesPanel).toContainText('4 corners');
      await expect(sitesPanel).toContainText('ceiling 90 m');
      await expect(sitesPanel).toContainText('drone1 · SYNCED');
      expect(mock.requests.some(r => r.method === 'GET' && r.path === '/geofence')).toBe(true);

      // Enter edit mode, change Max altitude to 75 m, click Save site -> sends PUT /geofence
      await rulesPanel.getByRole('button', { name: 'Edit site' }).click();
      const maxAltInput = rulesPanel
        .locator('.v1-rule-cell', { hasText: 'Max altitude' })
        .locator('input');
      await expect(maxAltInput).toBeEnabled();
      await maxAltInput.fill('75');

      await rulesPanel.getByRole('button', { name: 'Save site' }).click();

      await expect
        .poll(() => mock.requests.filter(r => r.method === 'PUT' && r.path === '/geofence').length)
        .toBe(1);

      const putReq = mock.requests.find(r => r.method === 'PUT' && r.path === '/geofence')!;
      expect(putReq.body).toMatchObject({
        max_altitude_m: 75,
        min_cruise_altitude_m: 10,
        rtl_return_alt_m: 35,
      });
      expect(Array.isArray(putReq.body.inclusion)).toBe(true);
      expect(putReq.body.inclusion).toHaveLength(4);

      // UI reloads saved fence and shows updated 75 m ceiling
      await expect(sitesPanel).toContainText('ceiling 75 m');
      expect(errors).toEqual([]);
    } finally {
      mock.dispose();
    }
  });

  test('Fleet order stays fixed (drone1, drone2, drone3) across Fly, Fleet, and Plan when status becomes degraded or blocked', async ({ page }) => {
    const errors = trackBrowserErrors(page);
    const mock = await installMockFleet(page);

    try {
      await page.goto('/fly/drone1');
      const flyRail = page.getByRole('region', { name: 'Fleet Rail' });
      await expect(flyRail.locator('.ui-card')).toHaveCount(3);
      expect(await flyRail.locator('.ui-card .ui-card-title').allTextContents()).toEqual([
        'drone1',
        'drone2',
        'drone3',
      ]);

      // Degrade drone3 via sustained stale telemetry -> badge shows DEGRADED · STALE, order stays fixed
      mock.setTelemetryFrozen('drone3', true);
      await expect(flyRail.locator('.ui-card', { hasText: 'drone3' })).toContainText('DEGRADED · STALE', {
        timeout: 8000,
      });
      expect(await flyRail.locator('.ui-card .ui-card-title').allTextContents()).toEqual([
        'drone1',
        'drone2',
        'drone3',
      ]);

      // Block drone3 via critical failsafe -> badge shows CRIT · FAILSAFE, order stays fixed on Fly, Fleet, and Plan
      mock.setTelemetryFrozen('drone3', false);
      mock.updateDrone('drone3', {
        failsafe: true,
        failsafe_reasons: ['geofence_breached'],
      });
      await expect(flyRail.locator('.ui-card', { hasText: 'drone3' })).toContainText('CRIT · FAILSAFE');
      expect(await flyRail.locator('.ui-card .ui-card-title').allTextContents()).toEqual([
        'drone1',
        'drone2',
        'drone3',
      ]);

      // Check Fleet screen order
      await page.locator('.v1-nav button', { hasText: 'Fleet' }).click();
      const fleetList = page.getByRole('region', { name: 'Fleet List' });
      await expect(fleetList.locator('.ui-card', { hasText: 'drone3' })).toContainText('CRIT · FAILSAFE');
      expect(await fleetList.locator('.ui-card .ui-card-title').allTextContents()).toEqual([
        'drone1',
        'drone2',
        'drone3',
      ]);

      // Check Plan screen drone selector order
      await page.locator('.v1-nav button', { hasText: 'Plan' }).click();
      const planOptions = await page.getByLabel('Drone', { exact: true }).locator('option').allTextContents();
      expect(planOptions).toEqual(['drone1', 'drone2', 'drone3']);
      expect(errors).toEqual([]);
    } finally {
      mock.dispose();
    }
  });

  test('Fly: a GPS fault shows on the badge immediately, and a short telemetry gap under 3 s is not STALE', async ({ page }) => {
    const errors = trackBrowserErrors(page);
    const mock = await installMockFleet(page);

    try {
      await page.goto('/fly/drone1');
      const flyRail = page.getByRole('region', { name: 'Fleet Rail' });
      const drone3Card = flyRail.locator('.ui-card', { hasText: 'drone3' });
      await expect(drone3Card).toContainText('READY');

      // 1. ~1 s telemetry gap is below the 3 s STALE rule: badge stays READY
      mock.setTelemetryFrozen('drone3', true);
      await page.waitForTimeout(1000);
      await expect(drone3Card).toContainText('READY');
      mock.setTelemetryFrozen('drone3', false);
      mock.pushTelemetry();

      // 2. A GPS fault is shown as soon as it arrives (no hold-off), and clears on recovery
      mock.updateDrone('drone3', { gps: { valid: false, satellites: 0 } });
      await expect(drone3Card).not.toContainText('READY', { timeout: 1500 });
      mock.updateDrone('drone3', { gps: { valid: true, satellites: 15 } });
      await expect(drone3Card).toContainText('READY');

      // 3. Sustained missed telemetry (> 3 s) -> DEGRADED · STALE, clears when frames resume
      mock.setTelemetryFrozen('drone3', true);
      await expect(drone3Card).toContainText('DEGRADED · STALE', { timeout: 8000 });
      expect(await flyRail.locator('.ui-card .ui-card-title').allTextContents()).toEqual([
        'drone1',
        'drone2',
        'drone3',
      ]);
      mock.setTelemetryFrozen('drone3', false);
      mock.pushTelemetry();
      await expect(drone3Card).toContainText('READY');
      expect(errors).toEqual([]);
    } finally {
      mock.dispose();
    }
  });

  test('Fly: a failing preflight poll shows BLOCKED · PREFLIGHT on the first poll', async ({ page }) => {
    test.setTimeout(35_000);
    const errors = trackBrowserErrors(page);
    const mock = await installMockFleet(page);
    const failingPreflight = {
      ...mock.preflights.drone3,
      ready: false,
      failing: ['gps'],
      checks: mock.preflights.drone3.checks.map(c =>
        c.id === 'gps' ? { ...c, ok: false, detail: 'No 3D GPS fix' } : c
      ),
    };

    try {
      await page.goto('/fly/drone1');
      const flyRail = page.getByRole('region', { name: 'Fleet Rail' });
      const drone3Card = flyRail.locator('.ui-card', { hasText: 'drone3' });
      await expect(drone3Card).toContainText('READY');

      const basePolls = mock.requests.filter(r => r.method === 'GET' && r.path === '/drones/drone3/preflight').length;
      mock.queuePreflightOnce('drone3', failingPreflight);
      await expect
        .poll(() => mock.requests.filter(r => r.method === 'GET' && r.path === '/drones/drone3/preflight').length, { timeout: 14_000 })
        .toBeGreaterThanOrEqual(basePolls + 1);
      await expect(drone3Card).toContainText('BLOCKED · PREFLIGHT', { timeout: 2000 });
      expect(await flyRail.locator('.ui-card .ui-card-title').allTextContents()).toEqual([
        'drone1',
        'drone2',
        'drone3',
      ]);
      expect(errors).toEqual([]);
    } finally {
      mock.dispose();
    }
  });

  test('Preflight: failing can_arm, failing failsafe, and unknown check id render BLOCK rows and lock launch', async ({ page }) => {
    const errors = trackBrowserErrors(page);
    const mock = await installMockFleet(page);

    mock.preflights.drone1 = {
      ...mock.preflights.drone1,
      ready: false,
      bvlos_mode: false,
      failing: ['can_arm', 'failsafe', 'parachute_check'],
      checks: [
        ...mock.preflights.drone1.checks.map(c => {
          if (c.id === 'can_arm') {
            return { ...c, ok: false, detail: 'PX4 refuses arming (can_arm=false); failures: local_position_invalid' };
          }
          if (c.id === 'failsafe') {
            return { ...c, ok: false, detail: 'PX4 failsafe active: gcs_connection_lost' };
          }
          return c;
        }),
        { id: 'parachute_check', ok: false, detail: 'Parachute squib circuit open' },
      ],
    };

    try {
      await page.goto('/plan/preflight');
      await expect(page.getByTestId('bvlos-preflight')).toBeVisible();

      const canArmRow = page.locator('[data-check="can_arm"]');
      await expect(canArmRow).toBeVisible();
      await expect(canArmRow).toHaveAttribute('data-ok', '0');
      await expect(canArmRow).toContainText('BLOCK');
      await expect(canArmRow).toContainText('PX4 refuses arming');
      await expect(canArmRow).toContainText('local_position_invalid');

      const failsafeRow = page.locator('[data-check="failsafe"]');
      await expect(failsafeRow).toBeVisible();
      await expect(failsafeRow).toHaveAttribute('data-ok', '0');
      await expect(failsafeRow).toContainText('BLOCK');
      await expect(failsafeRow).toContainText('PX4 failsafe active:');
      await expect(failsafeRow).toContainText('ground station link lost');

      const unknownRow = page.locator('[data-check="parachute_check"]');
      await expect(unknownRow).toBeVisible();
      await expect(unknownRow).toHaveAttribute('data-ok', '0');
      await expect(unknownRow).toContainText('BLOCK');
      await expect(unknownRow).toContainText('parachute_check');
      await expect(unknownRow).toContainText('Parachute squib circuit open');

      const startBtn = page.locator('.v1-pf-footer').getByRole('button', { name: /Authorize & start/i });
      await expect(startBtn).toBeDisabled();
      expect(errors).toEqual([]);
    } finally {
      mock.dispose();
    }
  });

  test('Fleet and Fly: drone shows blocked when only can_arm or failsafe check fails', async ({ page }) => {
    const errors = trackBrowserErrors(page);
    const mock = await installMockFleet(page);

    mock.preflights.drone2 = {
      ...mock.preflights.drone2,
      ready: false,
      bvlos_mode: false,
      failing: ['can_arm'],
      checks: mock.preflights.drone2.checks.map(c =>
        c.id === 'can_arm'
          ? { ...c, ok: false, detail: 'PX4 refuses arming (can_arm=false); failures: local_position_invalid' }
          : c
      ),
    };
    mock.preflights.drone3 = {
      ...mock.preflights.drone3,
      ready: false,
      bvlos_mode: false,
      failing: ['failsafe'],
      checks: mock.preflights.drone3.checks.map(c =>
        c.id === 'failsafe'
          ? { ...c, ok: false, detail: 'PX4 failsafe active: manual_control_signal_lost' }
          : c
      ),
    };

    try {
      await page.goto('/fleet');
      const fleetList = page.getByRole('region', { name: 'Fleet List' });
      const drone2FleetCard = fleetList.locator('.ui-card', { hasText: 'drone2' });
      const drone3FleetCard = fleetList.locator('.ui-card', { hasText: 'drone3' });

      await expect(drone2FleetCard).toContainText('BLOCKED');
      await expect(drone2FleetCard).toContainText('no position');
      await expect(drone3FleetCard).toContainText('BLOCKED');
      await expect(drone3FleetCard).toContainText('RC link lost');

      await page.locator('.v1-nav button', { hasText: 'Fly' }).click();
      const flyRail = page.getByRole('region', { name: 'Fleet Rail' });
      await expect(flyRail.locator('.ui-card', { hasText: 'drone2' })).toContainText('BLOCKED');
      await expect(flyRail.locator('.ui-card', { hasText: 'drone3' })).toContainText('BLOCKED');
      expect(errors).toEqual([]);
    } finally {
      mock.dispose();
    }
  });

  test('Alerts: failed traffic avoidance raises one pilot-action alert, occupied landing spot names action, and landing-zone not-checked variants show plain reasons', async ({ page }) => {
    const errors = trackBrowserErrors(page);
    const mock = await installMockFleet(page);

    try {
      await page.goto('/fly/drone1');

      // 1. Paired traffic_avoidance_triggered (ok=false) + traffic_avoidance_failed (ok=false) -> exactly ONE crit alert
      mock.pushLog({
        operator: 'px4',
        drone: 'drone1',
        command: 'traffic_avoidance_triggered',
        args: { icao: 'A1B2C3', callsign: 'N412SP', range_m: 380, prev_mode: 'OFFBOARD', action: 'NONE', result: 'failed', reason: 'mode rejected' },
        ok: false,
        message: 'traffic avoidance failed from OFFBOARD for aircraft N412SP: mode rejected',
      });
      mock.pushLog({
        operator: 'px4',
        drone: 'drone1',
        command: 'traffic_avoidance_failed',
        args: { icao: 'A1B2C3', callsign: 'N412SP', range_m: 380, prev_mode: 'OFFBOARD', action: 'NONE', result: 'failed', reason: 'mode rejected' },
        ok: false,
        message: 'ALERT: onboard traffic avoidance failed from OFFBOARD for aircraft N412SP: mode rejected; pilot action required',
      });

      const alertsBtn = page.locator('.v1-topbar button[title="Open alerts"]');
      await expect(alertsBtn).toContainText('1 alert', { timeout: 10000 });
      await alertsBtn.click();

      const drawer = page.getByRole('dialog', { name: 'Active Alerts' });
      await expect(drawer.getByTestId('pilot-alert')).toHaveCount(1);
      const avoidCard = drawer.getByTestId('pilot-alert').first();
      await expect(avoidCard).toHaveAttribute('data-level', 'warning');
      await expect(avoidCard).toContainText('Traffic avoidance failed: pilot action required');
      await expect(avoidCard).toContainText('pilot action required');
      await expect(avoidCard.getByRole('button', { name: 'Return home' })).toBeVisible();
      await expect(avoidCard.getByRole('button', { name: 'Hold' })).toBeVisible();

      // 2. landing_zone_occupied -> crit alert naming the action, plus the two not_checked variants
      mock.pushLog({
        operator: 'fleet-api',
        drone: 'drone2',
        command: 'landing_zone_occupied',
        args: {
          spot: [0, 0],
          occupants: [{ label: 'person', distance_m: 2.4 }],
          action: 'holding at 25 m and diverting to the backup spot R1 at 25 m',
        },
        ok: false,
        message: 'landing zone occupied: person 2.4 m from the landing spot',
      });
      mock.pushLog({
        operator: 'fleet-api',
        drone: 'drone2',
        command: 'landing_zone_check',
        args: { landing_zone: 'not_checked', reasons: ['gcs_connection_lost'] },
        ok: false,
        message: 'landing zone NOT checked: PX4 failsafe landing (gcs_connection_lost)',
      });
      mock.pushLog({
        operator: 'fleet-api',
        drone: 'drone3',
        command: 'land',
        args: { landing_zone: 'not_checked', reason: 'no_vantage_point' },
        ok: false,
        message: 'landing zone NOT checked: no vantage point inside the fence',
      });

      await expect(drawer.getByTestId('pilot-alert')).toHaveCount(4, { timeout: 10000 });

      const occupiedCard = drawer.getByTestId('pilot-alert').filter({ hasText: 'Landing spot occupied' });
      await expect(occupiedCard).toHaveCount(1);
      await expect(occupiedCard).toHaveAttribute('data-level', 'warning');
      await expect(occupiedCard).toContainText('diverting to the backup spot R1');

      const failsafeLzCard = drawer
        .getByTestId('pilot-alert')
        .filter({ hasText: 'Landing zone not checked: PX4 failsafe landing' });
      await expect(failsafeLzCard).toHaveCount(1);
      await expect(failsafeLzCard).toHaveAttribute('data-level', 'caution');
      await expect(failsafeLzCard).toContainText('ground station link lost');

      const noVantageCard = drawer
        .getByTestId('pilot-alert')
        .filter({ hasText: 'Landing without a landing-zone check: no safe vantage point inside the fence' });
      await expect(noVantageCard).toHaveCount(1);
      await expect(noVantageCard).toHaveAttribute('data-level', 'caution');

      expect(errors).toEqual([]);
    } finally {
      mock.dispose();
    }
  });

  test('Review: INFO findings render info badge and flight detail shows PX4 log id, ULog status, and missing placeholders', async ({ page }) => {
    const errors = trackBrowserErrors(page);
    const mock = await installMockFleet(page);

    mock.flights[0] = {
      ...mock.flights[0],
      verdict: 'WARNING',
      version: {
        ...mock.flights[0].version,
        px4_log_id: 7,
        px4_ulog_status: 'not_stable',
      },
      recording: {
        ...mock.flights[0].recording,
        px4_log_id: 7,
        px4_ulog_status: 'not_stable',
      },
      findings: [
        {
          code: 'px4_ulog_status_warning',
          severity: 'WARNING',
          subsystem: 'Flight Recording (PX4 ULog)',
          title: "PX4 ULog verification status is 'not_stable'",
          detail: "Onboard PX4 .ulg resolver reported px4_ulog_status='not_stable' instead of 'ok'.",
          recommendation: 'Inspect the PX4 SD card.',
        },
        {
          code: 'rally_point_landing',
          severity: 'INFO',
          subsystem: 'Return / Rally Points (RTL_TYPE 0)',
          title: 'RTL landed at rally point R1',
          detail: 'Touched down within 1.2 m of recorded rally point R1.',
          recommendation: 'Confirm the backup pad is clear.',
        },
      ],
    };

    const olderStart = Date.now() - 40 * 60 * 1000;
    mock.flights.push({
      ...mock.flights[0],
      id: 'flight-missing-ulog-drone2',
      drone: 'drone2',
      verdict: 'NOMINAL',
      start_iso: new Date(olderStart).toISOString(),
      end_iso: new Date(olderStart + 120_000).toISOString(),
      version: {
        git_sha: '9ae484d',
        px4_log_id: null,
        px4_ulog_status: null,
      },
      recording: {
        source: 'cloud_live',
        px4_log_id: null,
        px4_ulog_status: null,
      },
      findings: [
        {
          code: 'ALT_OK',
          severity: 'OK',
          subsystem: 'Altitude',
          title: 'Within altitude bounds',
          detail: 'Nominal.',
          recommendation: 'None',
        },
      ],
    });

    try {
      await page.goto('/review');
      const summary = page.getByRole('region', { name: 'Flight Summary and Timeline' });
      const mediaAndFindings = page.getByRole('region', { name: 'Flight Media and Findings' });

      // Flight 1 shows PX4 log id 7 and ULog status + warning text
      await expect(summary).toContainText('7');
      await expect(summary).toContainText(/not_stable/i);
      await expect(summary).toContainText("PX4 ULog verification status is 'not_stable'");

      // Switch to Findings tab -> INFO finding renders ui-state--info badge, not ui-state--warn
      await mediaAndFindings.getByRole('button', { name: /Findings/i }).click();
      const infoCard = mediaAndFindings.locator('.v1-finding-card', { hasText: 'RTL landed at rally point R1' });
      await expect(infoCard).toBeVisible();
      await expect(infoCard.locator('.ui-state--info')).toHaveText('INFO');
      await expect(infoCard.locator('.ui-state--warn')).toHaveCount(0);

      // Select Flight 2 with absent px4_log_id and px4_ulog_status -> shows "—"
      const rail = page.getByRole('region', { name: 'Flights and Jobs' });
      await rail.locator('.ui-card', { hasText: 'drone2' }).click();
      await expect(summary.locator('.ui-metric', { hasText: 'PX4 log' })).toContainText('—');
      await expect(summary.locator('.ui-metric', { hasText: 'ULog' })).toContainText('—');

      expect(errors).toEqual([]);
    } finally {
      mock.dispose();
    }
  });

  test('Plan: fence band sets default altitude 40 m, flags 20 m and 46 m with plain reasons, and accepts 30 m', async ({ page }) => {
    const errors = trackBrowserErrors(page);
    const mock = await installMockFleet(page);
    mock.fenceInfo.fence = {
      ...mock.fenceInfo.fence!,
      min_cruise_altitude_m: 25,
      max_altitude_m: 50,
      rtl_return_alt_m: 35,
    };

    try {
      await page.goto('/plan');
      const settingsPanel = page.getByRole('region', { name: 'Mission Settings' });
      const validationBar = page.getByRole('region', { name: 'Plan Validation and Actions' });
      const continueBtn = validationBar.getByRole('button', { name: /Continue to preflight/i });
      const altInput = settingsPanel.locator('.ui-field-row', { hasText: 'Altitude' }).locator('input');

      // Default altitude = clamp(40, 25, 50 - 5) = 40
      await expect(altInput).toHaveValue('40');
      await expect(continueBtn).toBeEnabled();

      // 20 m (< 25 m floor) -> flagged with plain reason, Continue disabled
      await altInput.fill('20');
      await expect(continueBtn).toBeDisabled();
      await expect(validationBar.locator('.ui-chip--crit')).toContainText(/25 m/);

      // 46 m (> 50 - 5 = 45 m max) -> flagged with plain reason, Continue disabled
      await altInput.fill('46');
      await expect(continueBtn).toBeDisabled();
      await expect(validationBar.locator('.ui-chip--crit')).toContainText(/45 m/);

      // 30 m (inside 25..45 m band) -> accepted, Continue enabled
      await altInput.fill('30');
      await expect(continueBtn).toBeEnabled();
      await expect(validationBar.locator('.ui-chip--crit')).toHaveCount(0);

      // Search look height also respects the same 25..45 m fence band
      await page.locator('.ui-tile', { hasText: 'Search' }).click();
      await page.mouse.click(940, 480);
      const lookInput = settingsPanel.locator('.ui-field-row', { hasText: 'Look height' }).locator('input');
      const transitInput = settingsPanel.locator('.ui-field-row', { hasText: 'Transit height' }).locator('input');

      await transitInput.fill('40');
      await lookInput.fill('20');
      await expect(continueBtn).toBeDisabled();
      await expect(validationBar.locator('.ui-chip--crit')).toContainText(/25 m/);

      await lookInput.fill('30');
      await expect(continueBtn).toBeEnabled();

      expect(errors).toEqual([]);
    } finally {
      mock.dispose();
    }
  });

  test('Session cookie lifecycle: login and stored-key reload call POST /api/session; logout calls DELETE /api/session', async ({ page }) => {
    const errors = trackBrowserErrors(page, [404]);
    const mock = await installMockFleet(page, { autoLogin: false });

    try {
      await page.goto('/fleet');
      const keyInput = page.locator('#operator-key');
      await expect(keyInput).toBeVisible();
      expect(mock.sessionCalls).toEqual([]);

      // 1. Manual login sends POST /api/session with Bearer key before entering the app
      await keyInput.fill('operator-manual-token');
      await page.getByRole('button', { name: 'Log in' }).click();

      await expect(page.locator('.v1-topbar')).toBeVisible();
      expect(mock.sessionCalls).toEqual([
        { method: 'POST', authorization: 'Bearer operator-manual-token' },
      ]);

      // 2. Reloading with a stored key refreshes POST /api/session automatically
      await page.reload();
      await expect(page.locator('.v1-topbar')).toBeVisible();
      expect(mock.sessionCalls).toEqual([
        { method: 'POST', authorization: 'Bearer operator-manual-token' },
        { method: 'POST', authorization: 'Bearer operator-manual-token' },
      ]);

      // 3. Logging out calls DELETE /api/session and returns to the key screen
      await page.locator('.v1-user-menu button[title^="Signed in as"]').click();
      await page.getByRole('menuitem', { name: 'Log out' }).click();

      await expect(keyInput).toBeVisible();
      await expect.poll(() => mock.sessionCalls.length).toBe(3);
      expect(mock.sessionCalls[2]).toEqual({ method: 'DELETE', authorization: '' });
      expect(errors).toEqual([]);
    } finally {
      mock.dispose();
    }
  });
});
