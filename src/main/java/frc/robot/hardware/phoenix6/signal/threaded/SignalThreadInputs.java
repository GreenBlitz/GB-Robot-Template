package frc.robot.hardware.phoenix6.signal.threaded;

import org.littletonrobotics.junction.AutoLog;

/**
 * Observations from the asynchronous sampler at queue drain. The signal inputs carry the measurements and timestamps. They cannot tell us about
 * rejected batches, overflows, or a stopped worker.
 */
@AutoLog
public class SignalThreadInputs {

	public boolean started = false;
	public boolean running = false;
	public boolean mainLoopFallback = false;
	public boolean faulted = false;
	public String faultMessage = "";

	public boolean isCANFD = false;
	public boolean isTimesyncActive = false;
	public boolean frequencyConfigOK = false;
	public double minAppliedFrequencyHz = 0;

	public int validUpdatesLastCycle = 0;
	public int degradedUpdatesLastCycle = 0;
	public int failedUpdatesLastCycle = 0;
	public int samplerExceptionsLastCycle = 0;
	public int droppedBatchesLastCycle = 0;
	// The ordering of successes and failures within the cycle is only known to the worker.
	public int consecutiveFailedBatches = 0;

}
