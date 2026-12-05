package org.firstinspires.ftc.teamcode.commands;

import com.arcrobotics.ftclib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.Indexer;

import java.util.function.DoubleSupplier;

public class Index extends CommandBase {
    private final Indexer indexer = Indexer.getInstance();
    private final DoubleSupplier powerSupplier;

    public Index(DoubleSupplier powerSupplier) {
        this.powerSupplier = powerSupplier;
        addRequirements(indexer);
    }

    @Override
    public void execute() {
        indexer.run(powerSupplier.getAsDouble());
    }
}
