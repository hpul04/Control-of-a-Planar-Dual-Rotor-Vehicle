function saveFig(f, name, cfg)
    if cfg.saveFigs
        saveas(f, fullfile(cfg.outDir, [name '.png']));
    end
end
