package frc.robot.hardware.phoenix6.signal.threaded;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.Timestamp;
import com.ctre.phoenix6.Utils;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Threads;
import frc.robot.Robot;
import frc.robot.hardware.phoenix6.BusChain;
import frc.utils.Conversions;
import frc.utils.alerts.Alert;
import frc.utils.alerts.AlertManager;
import frc.utils.alerts.PeriodicAlert;
import frc.utils.time.TimeUtil;
import org.littletonrobotics.junction.Logger;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.EnumMap;
import java.util.List;
import java.util.Map;
import java.util.concurrent.locks.ReentrantLock;

class Phoenix6SignalThread extends Thread {

	static final int THREAD_REAL_TIME_PRIORITY = 15;

	private static final double FREQUENCY_WINDOW_SECONDS = 1.0;
	private static final double MAX_SIGNAL_STALE_PERIODS = 5.0;
	private static final double MAX_NEGATIVE_LATENCY_TOLERANCE_SECONDS = 0.005;
	private static final double WAIT_TIMEOUT_PERIODS = 2.0;
	private static final long MAX_FAILURE_BACKOFF_MILLIS = 20L;
	private static final int MAX_BACKOFF_SHIFT = 3;
	private static final int STALLED_CYCLE_THRESHOLD = 5;

	enum ThreadState {

		NOT_STARTED,
		RUNNING,
		DEGRADED,
		FAULTED,
		STOPPED

	}

	private static final Map<BusChain, Phoenix6SignalThread> THREADS = new EnumMap<>(BusChain.class);

	static synchronized Phoenix6SignalThread getOrCreate(BusChain busChain) {
		return THREADS.computeIfAbsent(busChain, Phoenix6SignalThread::new);
	}

	private record RegisteredSignal(
		SignalSampleQueue queue,
		ThreadedSignalSampler sampler,
		SignalRequirement requirement,
		int[] statusSignalIndices
	) {}

	private record ActiveBatch(
		BaseStatusSignal[] statusSignals,
		BaseStatusSignal[] essentialSignals,
		BaseStatusSignal[] auxiliaryOnlySignals,
		RegisteredSignal[] registeredSignals
	) {}

	private final ReentrantLock lock;
	private final CANBus canBus;
	private final String logPath;
	private final List<BaseStatusSignal> statusSignals;
	private final List<RegisteredSignal> registeredSignals;

	private volatile ActiveBatch activeBatch;
	private volatile boolean hasStarted;
	private volatile boolean isRunning;
	private volatile boolean isFaulted;
	private volatile String faultMessage;
	private volatile boolean isCANFD;
	private volatile boolean isTimesyncActive;
	private volatile boolean isFrequencyConfigOK;
	private volatile double targetFrequencyHertz;
	private volatile double minAppliedFrequencyHertz;

	private boolean builderFrequencyConfigOK;
	private boolean auxiliaryHealthy;
	private double lastCycleStartTimeSeconds;
	private boolean isAlertRegistered;
	private boolean hasReportedFaultToDriverStation;
	private boolean isDegradedCycle;

	private boolean[] signalFreshMask;
	private boolean[] signalCommittedMask;
	private double[] lastAcceptedSystemTimestampsSeconds;
	private double[] lastAcceptedDeviceTimestampsSeconds;
	private double[] lastLiveSystemTimesSeconds;
	private boolean[] stagedSignalFreshMask;
	private double[] stagedValues;
	private double[] stagedSourceTimesSeconds;
	private boolean[] stagedLiveUpdates;
	private double lastFrameTimeSeconds = Double.NEGATIVE_INFINITY;
	private double[] lastPhoenixSourceTimesSeconds;
	private double[] stagedTimestampsSeconds;

	private int validUpdatesSinceLastCycle;
	private int degradedUpdatesSinceLastCycle;
	private int validUpdatesInWindow;
	private int consecutiveEmptyCycles;
	private int consecutiveFailedBatches;
	private long totalDegradedUpdates;
	private long totalFailedUpdates;
	private long totalDroppedBatches;
	private double windowStartTimeSeconds;
	private double effectiveFrequencyHertz;

	Phoenix6SignalThread(BusChain busChain) {
		super("Phoenix6SignalThread-" + busChain.getCANBus().getName());
		setDaemon(true);
		this.lock = new ReentrantLock();
		this.canBus = busChain.getCANBus();
		this.logPath = "Bus/" + canBus.getName() + "/SignalThread";
		this.statusSignals = new ArrayList<>();
		this.registeredSignals = new ArrayList<>();
		this.activeBatch = new ActiveBatch(new BaseStatusSignal[0], new BaseStatusSignal[0], new BaseStatusSignal[0], new RegisteredSignal[0]);
		this.hasStarted = false;
		this.isRunning = false;
		this.isFaulted = false;
		this.faultMessage = "";
		this.isCANFD = false;
		this.isTimesyncActive = false;
		this.isFrequencyConfigOK = true;
		this.targetFrequencyHertz = Phoenix6ThreadSignalBuilder.ODOMETRY_FREQUENCY_HERTZ;
		this.minAppliedFrequencyHertz = 0.0;
		this.builderFrequencyConfigOK = true;
		this.auxiliaryHealthy = true;
		this.lastCycleStartTimeSeconds = Double.NaN;
		this.isAlertRegistered = false;
		this.hasReportedFaultToDriverStation = false;
		this.isDegradedCycle = false;
	}

	boolean hasStarted() {
		return hasStarted;
	}

	SignalSampleQueue createQueue() {
		lock.lock();
		try {
			ensureNotStarted();
			return new SignalSampleQueue(this);
		} finally {
			lock.unlock();
		}
	}

	void registerSignal(
		SignalSampleQueue queue,
		ThreadedSignalSampler sampler,
		SignalRequirement requirement,
		double frequencyHertz,
		boolean frequencyConfigured,
		BaseStatusSignal... signals
	) {
		lock.lock();
		try {
			ensureNotStarted();
			targetFrequencyHertz = Math.max(targetFrequencyHertz, frequencyHertz);
			builderFrequencyConfigOK &= frequencyConfigured;
			int[] indices = resolveSignalIndices(signals);
			registeredSignals.add(new RegisteredSignal(queue, sampler, requirement, indices));
		} finally {
			lock.unlock();
		}
	}

	private void ensureNotStarted() {
		if (hasStarted) {
			throw new IllegalStateException("Cannot register signal on " + getName() + " after sampling thread has started");
		}
	}

	private int[] resolveSignalIndices(BaseStatusSignal... signals) {
		if (Robot.ROBOT_TYPE.isReplay() || signals == null || signals.length == 0) {
			return new int[0];
		}
		int validCount = 0;
		for (BaseStatusSignal signal : signals) {
			if (signal != null) {
				validCount++;
			}
		}
		int[] indices = new int[validCount];
		int cursor = 0;
		for (BaseStatusSignal signal : signals) {
			if (signal != null) {
				indices[cursor++] = addOrGetSignalIndex(signal);
			}
		}
		return indices;
	}

	private int addOrGetSignalIndex(BaseStatusSignal candidate) {
		for (int i = 0; i < statusSignals.size(); i++) {
			if (statusSignals.get(i) == candidate) {
				return i;
			}
		}
		statusSignals.add(candidate);
		return statusSignals.size() - 1;
	}

	void updateCycleSamples(double cycleStartTimeSeconds) {
		if (Double.compare(cycleStartTimeSeconds, lastCycleStartTimeSeconds) == 0) {
			return;
		}
		lastCycleStartTimeSeconds = cycleStartTimeSeconds;

		boolean wasRunningBeforeCycle = isRunning;
		boolean hasPeriodicStarted = TimeUtil.getCurrentCycleStartingTimeSeconds() > 0;
		if (hasPeriodicStarted) {
			startIfReady();
		}

		int updatesLastCycle;
		int degradedLastCycle;
		int currentConsecutiveFailures;
		long degradedUpdates;
		long failedUpdates;
		long droppedBatches;
		double measuredFrequencyHertz;

		lock.lock();
		try {
			for (RegisteredSignal registeredSignal : registeredSignals) {
				registeredSignal.queue().drainBufferedSamples();
			}

			updatesLastCycle = validUpdatesSinceLastCycle;
			degradedLastCycle = degradedUpdatesSinceLastCycle;
			validUpdatesSinceLastCycle = 0;
			degradedUpdatesSinceLastCycle = 0;

			currentConsecutiveFailures = consecutiveFailedBatches;
			degradedUpdates = totalDegradedUpdates;
			failedUpdates = totalFailedUpdates;
			droppedBatches = totalDroppedBatches;

			if (wasRunningBeforeCycle) {
				consecutiveEmptyCycles = updatesLastCycle == 0 ? consecutiveEmptyCycles + 1 : 0;
			}
			isDegradedCycle = currentConsecutiveFailures > 0 || degradedLastCycle > 0;

			updateFrequencyWindow(TimeUtil.getRealTimeSeconds());
			measuredFrequencyHertz = effectiveFrequencyHertz;
		} finally {
			lock.unlock();
		}

		if (hasPeriodicStarted && !Robot.ROBOT_TYPE.isReplay()) {
			logStatus(updatesLastCycle, currentConsecutiveFailures, degradedUpdates, failedUpdates, droppedBatches, measuredFrequencyHertz);
		}
	}

	private void updateFrequencyWindow(double currentTimeSeconds) {
		double elapsedSeconds = currentTimeSeconds - windowStartTimeSeconds;
		if (elapsedSeconds >= FREQUENCY_WINDOW_SECONDS) {
			effectiveFrequencyHertz = validUpdatesInWindow / elapsedSeconds;
			validUpdatesInWindow = 0;
			windowStartTimeSeconds = currentTimeSeconds;
		}
	}

	private void logStatus(
		int updatesLastCycle,
		int currentConsecutiveFailures,
		long degradedUpdates,
		long failedUpdates,
		long droppedBatches,
		double measuredFrequencyHertz
	) {
		registerAlertsIfNeeded();

		boolean faulted = isFaulted;
		if (faulted && !hasReportedFaultToDriverStation) {
			hasReportedFaultToDriverStation = true;
			DriverStation.reportError(getName() + " faulted: " + faultMessage, false);
		}

		ThreadState currentState = resolveThreadState();
		boolean odometryValid = currentState != ThreadState.FAULTED && currentState != ThreadState.STOPPED && updatesLastCycle > 0;

		Logger.recordOutput(logPath + "/State", currentState.name());
		Logger.recordOutput(logPath + "/Running", isRunning);
		Logger.recordOutput(logPath + "/Faulted", faulted);
		Logger.recordOutput(logPath + "/FaultMessage", faultMessage);
		Logger.recordOutput(logPath + "/OdometryValid", odometryValid);
		Logger.recordOutput(logPath + "/Degraded", isDegradedCycle);
		Logger.recordOutput(logPath + "/IsCANFD", isCANFD);
		Logger.recordOutput(logPath + "/IsTimesyncActive", isTimesyncActive);
		Logger.recordOutput(logPath + "/FrequencyConfigOK", isFrequencyConfigOK);
		Logger.recordOutput(logPath + "/RegisteredSignalsCount", activeBatch.statusSignals().length);
		Logger.recordOutput(logPath + "/ValidUpdatesLastCycle", updatesLastCycle);
		Logger.recordOutput(logPath + "/DegradedUpdatesTotal", degradedUpdates);
		Logger.recordOutput(logPath + "/FailedUpdatesTotal", failedUpdates);
		Logger.recordOutput(logPath + "/ConsecutiveFailedBatches", currentConsecutiveFailures);
		Logger.recordOutput(logPath + "/DroppedBatchesTotal", droppedBatches);
		Logger.recordOutput(logPath + "/MinAppliedFrequencyHz", minAppliedFrequencyHertz);
		Logger.recordOutput(logPath + "/EffectiveFrequencyHz", measuredFrequencyHertz);
	}

	private void registerAlertsIfNeeded() {
		if (isAlertRegistered) {
			return;
		}
		isAlertRegistered = true;
		AlertManager.addAlert(new PeriodicAlert(Alert.AlertType.ERROR, logPath + "/FaultedAt", () -> isFaulted, true));
		AlertManager.addAlert(
			new PeriodicAlert(
				Alert.AlertType.WARNING,
				logPath + "/StalledAt",
				() -> isRunning && consecutiveEmptyCycles >= STALLED_CYCLE_THRESHOLD
			)
		);
		AlertManager.addAlert(new PeriodicAlert(Alert.AlertType.WARNING, logPath + "/DegradedAt", () -> isRunning && isDegradedCycle));
	}

	ThreadState resolveThreadState() {
		if (!hasStarted) {
			return ThreadState.NOT_STARTED;
		}
		if (isFaulted) {
			return ThreadState.FAULTED;
		}
		if (!isRunning) {
			return ThreadState.STOPPED;
		}
		if (isDegradedCycle || consecutiveEmptyCycles > 0) {
			return ThreadState.DEGRADED;
		}
		return ThreadState.RUNNING;
	}

	private synchronized void startIfReady() {
		if (isRunning || hasStarted || Robot.ROBOT_TYPE.isReplay() || canBus == null) {
			return;
		}
		lock.lock();
		try {
			if (hasStarted || statusSignals.isEmpty()) {
				return;
			}
			isCANFD = canBus.isNetworkFD();
			activeBatch = buildActiveBatch();
			allocateStagingBuffers(activeBatch);
			isFrequencyConfigOK = builderFrequencyConfigOK;
			windowStartTimeSeconds = TimeUtil.getRealTimeSeconds();
			hasStarted = true;
			isRunning = true;
		} finally {
			lock.unlock();
		}

		super.start();
	}

	private ActiveBatch buildActiveBatch() {
		BaseStatusSignal[] allSignals = statusSignals.toArray(BaseStatusSignal[]::new);
		RegisteredSignal[] allRecorders = registeredSignals.toArray(RegisteredSignal[]::new);
		boolean[] isEssentialSignal = new boolean[allSignals.length];
		for (RegisteredSignal recorder : allRecorders) {
			if (recorder.requirement() == SignalRequirement.ESSENTIAL) {
				for (int index : recorder.statusSignalIndices()) {
					isEssentialSignal[index] = true;
				}
			}
		}

		List<BaseStatusSignal> essential = new ArrayList<>();
		List<BaseStatusSignal> auxiliaryOnly = new ArrayList<>();
		for (int i = 0; i < allSignals.length; i++) {
			if (isEssentialSignal[i]) {
				essential.add(allSignals[i]);
			} else {
				auxiliaryOnly.add(allSignals[i]);
			}
		}

		return new ActiveBatch(
			allSignals,
			essential.toArray(BaseStatusSignal[]::new),
			auxiliaryOnly.toArray(BaseStatusSignal[]::new),
			allRecorders
		);
	}

	@Override
	public void run() {
		try {
			Threads.setCurrentThreadPriority(true, THREAD_REAL_TIME_PRIORITY);
			ActiveBatch frozenBatch = activeBatch;
			configureBatchFrequencies(frozenBatch.statusSignals());
			while (isRunning && !Thread.currentThread().isInterrupted()) {
				updateBusMode(frozenBatch.statusSignals());
				double waitStartSeconds = TimeUtil.getRealTimeSeconds();
				StatusCode statusCode = waitForNextBatch(frozenBatch);
				if (Thread.currentThread().isInterrupted() || !isRunning) {
					break;
				}
				boolean accepted = processAcquiredBatch(frozenBatch, statusCode);
				if (!accepted) {
					double elapsedSeconds = Math.max(0.0, TimeUtil.getRealTimeSeconds() - waitStartSeconds);
					if (!applyFailureBackoff(elapsedSeconds)) {
						break;
					}
				}
			}
		} catch (Throwable throwable) {
			recordThreadFault(throwable);
		} finally {
			isRunning = false;
		}
	}

	private void recordThreadFault(Throwable throwable) {
		String detail = throwable.getMessage();
		faultMessage = detail == null || detail.isBlank()
			? throwable.getClass().getSimpleName()
			: throwable.getClass().getSimpleName() + ": " + detail;
		isFaulted = true;
	}

	private void updateBusMode(BaseStatusSignal[] signals) {
		if (!isCANFD && canBus != null && canBus.isNetworkFD()) {
			isCANFD = true;
			configureBatchFrequencies(signals);
		}
	}

	private StatusCode waitForNextBatch(ActiveBatch batch) {
		if (isCANFD) {
			double waitTimeoutSeconds = WAIT_TIMEOUT_PERIODS / targetFrequencyHertz;
			if (auxiliaryHealthy || batch.essentialSignals().length == 0) {
				return BaseStatusSignal.waitForAll(waitTimeoutSeconds, batch.statusSignals());
			}
			StatusCode essentialStatus = BaseStatusSignal.waitForAll(waitTimeoutSeconds, batch.essentialSignals());
			if (batch.auxiliaryOnlySignals().length > 0) {
				BaseStatusSignal.refreshAll(batch.auxiliaryOnlySignals());
			}
			return essentialStatus;
		}

		long sleepMillis = Math.max(1L, Math.round(Conversions.secondsToMilliSeconds(1.0 / targetFrequencyHertz)));
		try {
			Thread.sleep(sleepMillis);
		} catch (InterruptedException interruptedException) {
			Thread.currentThread().interrupt();
			return StatusCode.GeneralError;
		}
		return BaseStatusSignal.refreshAll(batch.statusSignals());
	}

	private boolean applyFailureBackoff(double elapsedWaitSeconds) {
		int failures = Math.max(1, consecutiveFailedBatches);
		long basePeriodMillis = Math.max(1L, Math.round(Conversions.secondsToMilliSeconds(1.0 / targetFrequencyHertz)));
		int shift = Math.min(failures - 1, MAX_BACKOFF_SHIFT);
		long targetIntervalMillis = Math.min(MAX_FAILURE_BACKOFF_MILLIS, basePeriodMillis << shift);
		long elapsedMillis = Math.round(Conversions.secondsToMilliSeconds(elapsedWaitSeconds));
		long remainingSleepMillis = targetIntervalMillis - elapsedMillis;
		if (remainingSleepMillis <= 0) {
			return true;
		}
		try {
			Thread.sleep(remainingSleepMillis);
			return true;
		} catch (InterruptedException interruptedException) {
			Thread.currentThread().interrupt();
			return false;
		}
	}

	private void configureBatchFrequencies(BaseStatusSignal[] signals) {
		if (signals.length == 0) {
			minAppliedFrequencyHertz = 0.0;
			return;
		}
		double currentMinHertz = computeMinAppliedFrequencyHertz(signals);
		if (currentMinHertz < targetFrequencyHertz) {
			StatusCode frequencyStatus = BaseStatusSignal.setUpdateFrequencyForAll(targetFrequencyHertz, signals);
			isFrequencyConfigOK = builderFrequencyConfigOK && frequencyStatus.isOK();
			currentMinHertz = computeMinAppliedFrequencyHertz(signals);
		} else {
			isFrequencyConfigOK = builderFrequencyConfigOK;
		}
		minAppliedFrequencyHertz = currentMinHertz;
	}

	private double computeMinAppliedFrequencyHertz(BaseStatusSignal[] signals) {
		if (signals.length == 0) {
			return 0.0;
		}
		double minFrequencyHertz = Double.POSITIVE_INFINITY;
		for (BaseStatusSignal signal : signals) {
			minFrequencyHertz = Math.min(minFrequencyHertz, signal.getAppliedUpdateFrequency());
		}
		return minFrequencyHertz;
	}

	private boolean isTransportFailure(StatusCode batchStatus) {
		return batchStatus == null
			|| batchStatus == StatusCode.InvalidNetwork
			|| batchStatus == StatusCode.InvalidParamValue
			|| batchStatus == StatusCode.MultiSignalNotSupported;
	}

	private boolean processAcquiredBatch(ActiveBatch currentBatch, StatusCode batchStatus) {
		BaseStatusSignal[] signals = currentBatch.statusSignals();
		RegisteredSignal[] recorders = currentBatch.registeredSignals();

		if (signals.length == 0 || recorders.length == 0 || isTransportFailure(batchStatus)) {
			recordRejectedBatch();
			return false;
		}

		evaluateSignalFreshness(signals);

		double phoenixTimeSeconds = Utils.getCurrentTimeSeconds();
		double frameTimeSeconds = TimeUtil.getRealTimeSeconds();
		boolean frameReady = Double.isFinite(frameTimeSeconds) && frameTimeSeconds > lastFrameTimeSeconds;
		boolean degraded = false;

		for (int i = 0; i < recorders.length; i++) {
			RegisteredSignal recorder = recorders[i];
			boolean fresh = stageReading(i, recorder, signals, phoenixTimeSeconds, frameTimeSeconds);
			if (!fresh) {
				if (recorder.requirement() == SignalRequirement.ESSENTIAL) {
					frameReady = false;
				} else {
					degraded = true;
				}
			}
		}

		for (int i = 0; i < signals.length; i++) {
			if (signalFreshMask[i]) {
				lastLiveSystemTimesSeconds[i] = signals[i].getAllTimestamps().getSystemTimestamp().getTime();
			}
		}
		if (frameReady) {
			commitAcceptedSignalTimestamps(signals, recorders);
			auxiliaryHealthy = !degraded;
			isTimesyncActive = !degraded && areCommittedSignalsTimesynced(signals);
			lastFrameTimeSeconds = frameTimeSeconds;
		}
		publishSamples(recorders, frameReady, degraded);
		return frameReady;
	}

	private boolean stageReading(
		int i,
		RegisteredSignal recorder,
		BaseStatusSignal[] signals,
		double phoenixTimeSeconds,
		double frameTimeSeconds
	) {
		ThreadedSignalSampler sampler = recorder.sampler();
		double value = sampler.captureValue(phoenixTimeSeconds);
		Timestamp sourceTime = sampler.getSignal().getTimestamp();
		double sourceTimeSeconds = stagedSourceTimesSeconds[i];
		if (!ThreadedSignalSampler.hasMeasurementTime(sourceTime)) {
			sourceTimeSeconds = Double.NaN;
		} else if (sourceTime.getTime() != lastPhoenixSourceTimesSeconds[i] || !Double.isFinite(sourceTimeSeconds)) {
			sourceTimeSeconds = frameTimeSeconds + (sourceTime.getTime() - phoenixTimeSeconds);
			lastPhoenixSourceTimesSeconds[i] = sourceTime.getTime();
		}
		double valueTimeSeconds = sampler.valueTimeSeconds(sourceTimeSeconds, frameTimeSeconds);
		boolean fresh = areRequiredSignalsFresh(recorder.statusSignalIndices()) && Double.isFinite(value) && Double.isFinite(valueTimeSeconds);
		stagedSignalFreshMask[i] = fresh;
		stagedValues[i] = value;
		stagedSourceTimesSeconds[i] = sourceTimeSeconds;
		stagedTimestampsSeconds[i] = valueTimeSeconds;
		stagedLiveUpdates[i] = Double.isFinite(value)
			&& Double.isFinite(valueTimeSeconds)
			&& hasNewLiveInput(signals, recorder.statusSignalIndices());
		return fresh;
	}

	private boolean hasNewLiveInput(BaseStatusSignal[] signals, int[] indices) {
		for (int index : indices) {
			if (signalFreshMask[index] && signals[index].getAllTimestamps().getSystemTimestamp().getTime() > lastLiveSystemTimesSeconds[index]) {
				return true;
			}
		}
		return false;
	}

	private void evaluateSignalFreshness(BaseStatusSignal[] signals) {
		double maxAgeSeconds = MAX_SIGNAL_STALE_PERIODS / targetFrequencyHertz;
		for (int i = 0; i < signals.length; i++) {
			signalFreshMask[i] = isSignalFresh(signals[i], i, maxAgeSeconds);
		}
	}

	private boolean isSignalFresh(BaseStatusSignal signal, int index, double maxAgeSeconds) {
		if (!signal.getStatus().isOK()) {
			return false;
		}
		Timestamp systemTimestamp = signal.getAllTimestamps().getSystemTimestamp();
		if (
			!ThreadedSignalSampler.hasMeasurementTime(systemTimestamp)
				|| systemTimestamp.getTime() <= lastAcceptedSystemTimestampsSeconds[index]
				|| systemTimestamp.getTime() < lastLiveSystemTimesSeconds[index]
		) {
			return false;
		}
		Timestamp deviceTimestamp = signal.getAllTimestamps().getDeviceTimestamp();
		if (
			deviceTimestamp.isValid()
				&& (!Double.isFinite(deviceTimestamp.getTime()) || deviceTimestamp.getTime() <= lastAcceptedDeviceTimestampsSeconds[index])
		) {
			return false;
		}
		double latencySeconds = signal.getTimestamp().getLatency();
		return latencySeconds >= -MAX_NEGATIVE_LATENCY_TOLERANCE_SECONDS && latencySeconds <= maxAgeSeconds;
	}

	private boolean areRequiredSignalsFresh(int[] requiredIndices) {
		if (requiredIndices.length == 0) {
			return false;
		}
		for (int signalIndex : requiredIndices) {
			if (signalIndex < 0 || signalIndex >= signalFreshMask.length || !signalFreshMask[signalIndex]) {
				return false;
			}
		}
		return true;
	}

	private void commitAcceptedSignalTimestamps(BaseStatusSignal[] signals, RegisteredSignal[] recorders) {
		Arrays.fill(signalCommittedMask, false);
		for (int m = 0; m < recorders.length; m++) {
			if (stagedSignalFreshMask[m]) {
				for (int signalIndex : recorders[m].statusSignalIndices()) {
					signalCommittedMask[signalIndex] = true;
				}
			}
		}
		for (int i = 0; i < signals.length; i++) {
			if (signalCommittedMask[i]) {
				lastAcceptedSystemTimestampsSeconds[i] = signals[i].getAllTimestamps().getSystemTimestamp().getTime();
				Timestamp deviceTimestamp = signals[i].getAllTimestamps().getDeviceTimestamp();
				lastAcceptedDeviceTimestampsSeconds[i] = deviceTimestamp.isValid() ? deviceTimestamp.getTime() : Double.NEGATIVE_INFINITY;
			}
		}
	}

	private boolean areCommittedSignalsTimesynced(BaseStatusSignal[] signals) {
		boolean anyCommitted = false;
		for (int i = 0; i < signals.length; i++) {
			if (signalCommittedMask[i]) {
				anyCommitted = true;
				if (!signals[i].getAllTimestamps().getDeviceTimestamp().isValid()) {
					return false;
				}
			}
		}
		return anyCommitted;
	}

	private void publishSamples(RegisteredSignal[] recorders, boolean frameReady, boolean degraded) {
		lock.lock();
		try {
			boolean anyQueueOverflowed = false;
			for (int m = 0; m < recorders.length; m++) {
				SignalSampleQueue queue = recorders[m].queue();
				if ((stagedLiveUpdates[m] || frameReady) && Double.isFinite(stagedTimestampsSeconds[m])) {
					queue.updateLatest(stagedValues[m], stagedTimestampsSeconds[m]);
				}
				if (frameReady) {
					anyQueueOverflowed |= queue.insert(stagedValues[m], stagedTimestampsSeconds[m]);
				}
			}
			if (!frameReady) {
				countRejectedBatch();
				return;
			}
			if (anyQueueOverflowed) {
				totalDroppedBatches++;
			}
			if (degraded) {
				degradedUpdatesSinceLastCycle++;
				totalDegradedUpdates++;
			}
			consecutiveFailedBatches = 0;
			validUpdatesSinceLastCycle++;
			validUpdatesInWindow++;
		} finally {
			lock.unlock();
		}
	}

	private void recordRejectedBatch() {
		lock.lock();
		try {
			countRejectedBatch();
		} finally {
			lock.unlock();
		}
	}

	private void countRejectedBatch() {
		isTimesyncActive = false;
		totalFailedUpdates++;
		consecutiveFailedBatches++;
	}

	private void allocateStagingBuffers(ActiveBatch batch) {
		int signalCount = batch.statusSignals().length;
		lastAcceptedSystemTimestampsSeconds = new double[signalCount];
		lastAcceptedDeviceTimestampsSeconds = new double[signalCount];
		lastLiveSystemTimesSeconds = new double[signalCount];
		Arrays.fill(lastAcceptedSystemTimestampsSeconds, Double.NEGATIVE_INFINITY);
		Arrays.fill(lastAcceptedDeviceTimestampsSeconds, Double.NEGATIVE_INFINITY);
		Arrays.fill(lastLiveSystemTimesSeconds, Double.NEGATIVE_INFINITY);
		signalFreshMask = new boolean[signalCount];
		signalCommittedMask = new boolean[signalCount];

		int recorderCount = batch.registeredSignals().length;
		stagedSignalFreshMask = new boolean[recorderCount];
		stagedValues = new double[recorderCount];
		stagedSourceTimesSeconds = new double[recorderCount];
		lastPhoenixSourceTimesSeconds = new double[recorderCount];
		Arrays.fill(lastPhoenixSourceTimesSeconds, Double.NaN);
		stagedLiveUpdates = new boolean[recorderCount];
		stagedTimestampsSeconds = new double[recorderCount];
	}

}
